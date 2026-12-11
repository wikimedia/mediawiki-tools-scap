# -*- coding: utf-8 -*-

"""Scap command for applying security patches for the train."""
import argparse
import filecmp
import glob
import os
import re
import shutil
import subprocess
import sys
from collections import defaultdict
from datetime import timedelta, datetime
from typing import Iterator, Optional

from scap import cli, utils, git, lint, lock, main
from scap.phorge_conduit import PhorgeConduit
from scap.runcmd import gitcmd, FailedCommand
from scap.utils import BRANCH_RE

APPLIED = 1
ALREADY_APPLIED = 2
FAILED = 3
SKIPPED = 4
GIT_NOT_CLEAN = 5
ERROR = 6

KNOWN_RESULTS = {
    APPLIED: "APPLIED",
    ALREADY_APPLIED: "ALREADY APPLIED",
    FAILED: "FAILED",
    SKIPPED: "SKIPPED",
    GIT_NOT_CLEAN: "GIT NOT CLEAN",
    ERROR: "ERROR",
}

NUMBERED_PATCH_NAME_RE = r"(\d+)-(T\d+\.patch)"


@cli.command(
    "apply-patches",
    help="Apply security patches for train",
    primary_deploy_server_only=True,
)
class ApplyPatches(cli.Application):
    """Apply security patches for train"""

    class NotificationInfo:
        def __init__(self, patches_path, patch, target_release_for_fixes):
            patch_info_re = rf"{patches_path}/[^/]+/(?P<module>.+)/(?P<patch_name>(\d+-)?(?P<patch_task>T\d+).patch)(\.updated)?$"
            patch_info = re.match(patch_info_re, patch.path())

            self.patch_name = patch_info.group("patch_name")
            self.patch_task = patch_info.group("patch_task")
            # Core, or particular extension/skin
            self.module = patch_info.group("module")
            self.target_release_for_fixes = target_release_for_fixes

    @cli.argument(
        "--train",
        action="store",
        help='train version number (e.g., "1.35.0-wmf30")',
        metavar="TRAIN",
        required=True,
        type=lambda arg: utils.version_argument_parser(arg, allow_auto=False),
    )
    @cli.argument(
        "--abort-git-am-on-fail",
        action=argparse.BooleanOptionalAction,
        default=True,
        help='Run "git am --abort" if patch application fails',
        required=False,
    )
    def main(self, *extra_args):
        def unsuccessful(res):
            return res in [FAILED, GIT_NOT_CLEAN, ERROR]

        os.umask(self.config["umask"])
        self._post_init()

        train = self.arguments.train
        srcroot = os.path.abspath(
            os.path.join(self.config["stage_dir"], "php-%s" % train)
        )
        patch_path = os.path.abspath(os.path.join(self.config["patch_path"], train))

        patches = SecurityPatches(patch_path)

        results = []

        curdir = None
        apply_in_curdir = True

        if len(patches) == 0 and self.config["require_security_patches"]:
            raise SystemExit(
                f"No security patches found for {train}!\nRun again with -Drequire_security_patches:False to disable this check."
            )

        def output_line(line):
            self.output_line(line, sensitive=True)

        for patch in patches:
            if patch.dirname() != curdir:
                apply_in_curdir = True
                curdir = patch.dirname()

            if apply_in_curdir and not patch.path().endswith(".dropped"):
                ret = patch.apply(
                    srcroot, self.arguments.abort_git_am_on_fail, output_line
                )
                if ret not in KNOWN_RESULTS:
                    sys.exit("Patch.apply returned unknown value {!r}".format(ret))
                if unsuccessful(ret):
                    apply_in_curdir = False
            else:
                ret = SKIPPED

            results.append((ret, patch))

        for ret, patch in results:
            output_line("[{}] {}".format(KNOWN_RESULTS[ret], patch.path()))

        any_failed = any(ret == FAILED for (ret, _) in results)
        if any_failed and self.config["notify_patch_failures"]:
            self._notify_failures(results)

        any_already_applied = any(ret == ALREADY_APPLIED for (ret, _) in results)
        if any_already_applied and self.config["notify_patch_failures"]:
            self._notify_already_applied(results)

        any_unsuccessful = any(unsuccessful(ret) for (ret, _) in results)
        if any_unsuccessful:
            sys.exit("At least one patch did not apply successfully")

        return 0

    def _post_init(self):
        """
        Initialization that requires self.config
        """

        self.patch_path_on_deploy_host = self.config[
            "notify_patch_failures_deploy_server_patch_path"
        ]

        def disable_patch_failure_notifications():
            self.get_logger().warning("Disabling patch failure notifications")
            self.config["notify_patch_failures"] = False

        if self.config["notify_patch_failures"]:
            patch_bot_phorge_token = self.config["patch_bot_phorge_token"]
            if not patch_bot_phorge_token or str(patch_bot_phorge_token).strip() == "":
                self.get_logger().warning("No patch bot token configured")
                disable_patch_failure_notifications()
                return

            self.phorge_conduit = PhorgeConduit(
                self.config["phorge_url"],
                self.config["patch_bot_phorge_token"],
                self.config["web_proxy"],
            )
            try:
                # Retrieve patch bot PHID programmatically
                patch_bot_name = self.config["patch_bot_phorge_name"]
                patch_bot_user = self.phorge_conduit.user_by_name(
                    patch_bot_name, {"isBot": True}
                )
                if patch_bot_user:
                    self.security_patch_bot_phid = patch_bot_user["phid"]
                else:
                    self.get_logger().warning(
                        f'Could not find patch bot user with name "{patch_bot_name}"'
                    )
                    disable_patch_failure_notifications()
            except Exception as e:
                self.get_logger().warning("Could not retrieve PHID of patch bot: %s", e)
                disable_patch_failure_notifications()

    def _notify_failures(self, results):
        self.get_logger().info("Notifying security patch tasks of the failures")

        try:
            target_release_for_fixes = self._determine_release_for_fixes()
            for patch in [patch for ret, patch in results if ret == FAILED]:
                self._notify_failure(patch, target_release_for_fixes)
        except Exception as e:
            self.get_logger().warning(
                "Failure while trying to notify security patch errors:\n%s", e
            )

    def _determine_release_for_fixes(self):
        def is_valid(task):
            return task["status"] not in ["declined", "invalid"]

        train_tasks = utils.get_train_blockers_info(
            self.config["train_blockers_url"], self.config["web_proxy"]
        )
        current = train_tasks["current"]

        # ## If the patches are being applied on a MW version branch (typically as part of the branch cut process) ## #
        if self._using_version_branch():
            if current["version"] != self.arguments.train:
                raise Exception(
                    f"Tried to apply patches to version {self.arguments.train} but current train version is"
                    f" {current['version']}. This situation is currently not handled by the patch notifier"
                )

            return current

        # ## If the patches are being applied on mainline branch (typically as part of nightly checks) ## #

        # If the current task is valid and its corresponding branch hasn't been created yet, that's where we want the
        # fixed patches to be
        most_recent_version = utils.get_current_train_version_from_gerrit(
            self.config["gerrit_url"]
        )
        if is_valid(current) and current["version"] != most_recent_version:
            return current

        # Otherwise, let's find the next valid train task
        tasks_by_date = train_tasks["dated"]
        current_task_date = datetime.strptime(current["date"], "%Y-%m-%d").date()
        next_task_date = current_task_date + timedelta(days=7)
        for _ in range(1, len(tasks_by_date)):
            next_task = tasks_by_date[next_task_date.isoformat()]
            if is_valid(next_task):
                return next_task
            next_task_date += timedelta(days=7)

        raise Exception(
            "Could not find a single valid release task scheduled! This should not happen"
        )

    def _notify_failure(self, patch, target_release_for_fixes):
        notification_info = ApplyPatches.NotificationInfo(
            self.config["patch_path"], patch, target_release_for_fixes
        )

        # If the failure was already reported, don't spam
        if self._patch_task_has_been_notified(notification_info):
            self.get_logger().info(
                f"""Already notified failure for "{notification_info.module}/{notification_info.patch_name}"."""
                " Skipping"
            )
            return

        release_task_id = notification_info.target_release_for_fixes["task_id"]
        release_task_phid = self.phorge_conduit.base_task_info(release_task_id)["phid"]
        notification = self._compose_notification(notification_info)
        self.phorge_conduit.edit_task(
            notification_info.patch_task,
            [
                {"type": "status", "value": "open"},
                {"type": "priority", "value": "unbreak"},
                {"type": "parents.add", "value": [release_task_phid]},
                {"type": "comment", "value": notification},
            ],
        )
        self.get_logger().info(f"Notified failure for {notification_info.patch_name}")

    def _patch_task_has_been_notified(self, notification_info):
        base_task_info = self.phorge_conduit.base_task_info(
            notification_info.patch_task
        )

        def task_is_open():
            return base_task_info["fields"]["status"]["name"] == "Open"

        def priority_is_unbreak():
            return base_task_info["fields"]["priority"]["name"] == "Unbreak Now!"

        def is_subtask_of_release_task():
            release_task = notification_info.target_release_for_fixes["task_id"]
            return release_task in self.phorge_conduit.parents_of(
                notification_info.patch_task
            )

        def bot_comment_for_patch_is_present():
            target_release_version = notification_info.target_release_for_fixes[
                "version"
            ]
            if self._using_version_branch():
                patch_dir = target_release_version
            else:
                patch_dir = "next"

            return any(
                notification_info.patch_name in text
                and target_release_version in text
                and f"{patch_dir}/{notification_info.module}" in text
                for text in self._patch_bot_comment_texts(notification_info.patch_task)
            )

        return (
            task_is_open()
            and priority_is_unbreak()
            and is_subtask_of_release_task()
            and bot_comment_for_patch_is_present()
        )

    def _patch_bot_comment_texts(self, task_id) -> list[str]:
        """Returns the latest text of each comment the patch bot made on task_id"""
        return [
            # ["comments"][0] holds the latest revision of a comment
            comment["comments"][0]["content"]["raw"]
            for comment in self.phorge_conduit.task_comments(
                task_id, {"authorPHIDs": [self.security_patch_bot_phid]}
            )
        ]

    def _using_version_branch(self):
        return BRANCH_RE.match(self.arguments.train)

    def _compose_notification(self, notification_info):
        patch_name = notification_info.patch_name
        module = notification_info.module
        target_release_task = notification_info.target_release_for_fixes["task_id"]
        target_release_version = notification_info.target_release_for_fixes["version"]

        if self._using_version_branch():
            header = (
                "===== {icon circle color=red} Patch is blocking this week's MediaWiki train!\n"
                f"Patch `{patch_name}` is currently failing to apply for version {target_release_version}"
                f" of `{module}`. MW train cannot move forward until the patch is fixed"
                f" ({target_release_task})\n"
                "**Please note you can disregard any existing previous messages in this task from"
                f" SecurityPatchBot concerning version {target_release_version}. To unblock the"
                " train, run one of the commands in this message**\n"
            )
            patch_dir = target_release_version
        else:
            header = (
                "===== {icon circle color=orange} Patch is blocking upcoming release\n"
                f"Patch `{patch_name}` is currently failing to apply for the most recent code in the"
                f" mainline branch of `{module}`. This is blocking MediaWiki release"
                f" `{target_release_version}`({target_release_task})\n"
            )
            patch_dir = "next"

        return header + (
            "\n"
            "---\n"
            "//If the patch needs to be rebased//\n"
            "\n"
            "A new version of the patch can be placed at the right location in the deployment server"
            " with the following Scap command:\n"
            "```\n"
            "REVISED_PATCH=<path_to_revised_patch>\n"
            "scap update-patch --message-body 'Rebase to solve merge conflicts'"
            f""" {self.patch_path_on_deploy_host}/{patch_dir}/{module}/{patch_name} "$REVISED_PATCH" """
            "```\n"
            "---\n"
            "//If the patch has been made public//\n"
            "\n"
            "The patch can be dropped in the deployment server with the following Scap command:\n"
            "```\n"
            "scap remove-patch --message-body 'Dropping patch already made public'"
            f" {self.patch_path_on_deploy_host}/{patch_dir}/{module}/{patch_name}"
            "```"
        )

    def _notify_already_applied(self, results):
        self.get_logger().info(
            "Notifying security patch tasks of patches that are already applied"
        )

        try:
            for patch in [patch for ret, patch in results if ret == ALREADY_APPLIED]:
                self._notify_already_applied_patch(patch)
        except Exception as e:
            self.get_logger().warning(
                f"Failure while trying to notify already applied security patches:\n{e}"
            )

    def _notify_already_applied_patch(self, patch):
        notification_info = ApplyPatches.NotificationInfo(
            self.config["patch_path"], patch, None
        )
        patch_task = notification_info.patch_task
        patch_dir = self.arguments.train if self._using_version_branch() else "next"
        patch_path = f"{self.patch_path_on_deploy_host}/{patch_dir}/{notification_info.module}/{notification_info.patch_name}"

        if any(
            "already applied" in text and patch_path in text
            for text in self._patch_bot_comment_texts(patch_task)
        ):
            self.get_logger().info(
                f"Already notified that {patch_path} is already applied. Skipping"
            )
            return

        notification = self._compose_already_applied_notification(
            notification_info, patch_path
        )
        self.phorge_conduit.edit_task(
            patch_task, [{"type": "comment", "value": notification}]
        )
        self.get_logger().info(
            f"Notified {patch_task} that {patch_path} is already applied"
        )

    def _compose_already_applied_notification(self, notification_info, patch_path):
        if self._using_version_branch():
            code = f"version {self.arguments.train}"
        else:
            code = "the most recent code in the mainline branch"

        return (
            "===== {icon info-circle color=blue} Patch is already applied\n"
            f"Patch `{notification_info.patch_name}` is already applied in {code}"
            f" of `{notification_info.module}`. The patch makes no changes and can be removed.\n"
            "\n"
            "To remove the patch from the deployment server, run this command:\n"
            "```\n"
            "scap remove-patch --message-body 'Remove patch that is already applied'"
            f" {patch_path}\n"
            "```"
        )


class PatchOperationBase(cli.Application):
    """Base class for patch operations with common setup functionality."""

    def setup_patch_environment(self):
        """Common setup for patch operations: umask, git clean check, env vars."""
        os.umask(self.config["umask"])

        if not git_is_clean(self.config["patch_path"]):
            utils.abort(f"git is not clean: {self.config['patch_path']}")

        git.set_env_vars_for_user()

    def _gitcmd(self, *args):
        """Execute git command in the patches directory."""
        gitcmd(*args, cwd=self.config["patch_path"])

    def _parse_patch_path(self, patch_path):
        """Parse a patch path and extract version, module, and patch name."""
        patch_info_re = (
            rf"{self.config['patch_path']}/(?P<version>[^/]+)/(?P<module>.+)"
            rf"/(?P<patch_name>{NUMBERED_PATCH_NAME_RE})$"
        )
        match = re.match(patch_info_re, patch_path)
        if not match:
            raise Exception(
                f'"{patch_path}" does not look like a security patch path or the location is not right'
            )

        return {
            "path": patch_path,
            "version": match.group("version"),
            "module": match.group("module"),
            "patch_name": match.group("patch_name"),
        }

    def _prime_target_version_dir(self, version, operation_name="patch"):
        """Create target version directory by copying from latest patches."""
        target_version_dir = os.path.join(self.config["patch_path"], version)
        latest_patches = utils.select_latest_patches(self.config["patch_path"])

        if not latest_patches:
            self.get_logger().warning(
                f"Could not find any previous security patches. Is the {self.config['patch_path']} dir in a"
                " healthy state?"
            )
            return

        self.get_logger().info(
            f"Copying patches from {latest_patches} to {target_version_dir}"
        )
        shutil.copytree(latest_patches, target_version_dir)

        self._gitcmd("add", "--all")
        self._gitcmd(
            "commit",
            "-m",
            f"Scap {operation_name}: initial patches for {version}",
        )

    def _sanity_check_next_patch_state(self, patch_path):
        """Validate the state of .dropped/.updated files for a next patch."""
        dropped = patch_path + ".dropped"
        updated = patch_path + ".updated"

        dropped_exists = os.path.exists(dropped)
        updated_exists = os.path.exists(updated)
        patch_path_exists = os.path.exists(patch_path)

        # Sanity checks
        if dropped_exists and updated_exists:
            raise Exception(
                f"Invalid state: {dropped} and {updated} should not both exist"
            )
        if (dropped_exists or updated_exists) and patch_path_exists:
            raise Exception(
                f"Invalid state: {dropped} or {updated} should not exist if {patch_path} exists"
            )

        return dropped_exists, updated_exists, patch_path_exists


@cli.command("update-patch", primary_deploy_server_only=True)
class UpdatePatch(PatchOperationBase):
    """
    Update/create a security patch and commit the changes

    The MediaWiki version directory is not required to exist yet, in that case a
    new directory for the version will be created and populated with the patches
    from the most recent available version. The specified patch will then be
    updated.

    Example usage:
    scap update-patch --message-body "Rebase to solve merge conflicts with mainline code" \\
        /srv/patches/1.42.0-wmf.20/core/01-T123456.patch /home/jdoe/01-T123456-revised.patch
    """

    @cli.argument(
        "--message-body",
        default=None,
        help="Optional body to add to the commit message",
    )
    @cli.argument(
        "patch_path",
        help="Full path to the security patch to update",
    )
    @cli.argument(
        "revised_patch_path",
        type=argparse.FileType("r"),
        help="Full path to the revised security patch",
    )
    def main(self, *extra_args):
        with self.lock_mediawiki_staging(reason="Updating security patches"):
            return self._run_patch_operation(*extra_args)

    def _run_patch_operation(self, *extra_args):
        try:
            self.setup_patch_environment()

            # Parse patch path and initialize instance variables
            patch_info = self._parse_patch_path(self.arguments.patch_path)
            self.patch_name = patch_info["patch_name"]
            self.module = patch_info["module"]
            self.target_version = patch_info["version"]
            self.target_version_dir = os.path.join(
                self.config["patch_path"], self.target_version
            )

            if self.target_version == "next":
                update_next_patches(self.config["patch_path"], self.get_logger())
                self._sanity_check_next_patch_state(self.arguments.patch_path)

            if not os.path.isdir(self.target_version_dir):
                self.get_logger().info(
                    f"Directory for version {self.target_version} does not exist yet and will be created"
                )
                self._prime_target_version_dir(self.target_version, "update-patch")

            self._update_patch()
            self._gitcmd("add", "--all")
            if git_is_clean(self.config["patch_path"]):
                self.get_logger().info("Patch has not changed. Nothing else to do")
                return

            commit_message = [
                "-m",
                f"Scap update-patch: {self.target_version}/{self.module}/{self.patch_name}",
            ]
            if self.arguments.message_body:
                commit_message += ["-m", self.arguments.message_body]
            self._gitcmd("commit", *commit_message)

            self.get_logger().info(f"Patch {self.arguments.patch_path} updated")
        except Exception as e:
            utils.abort(f"Failed to update patch: {e}")

    def _update_patch(self):
        if self.target_version != "next":
            os.makedirs(os.path.dirname(self.arguments.patch_path), exist_ok=True)
            shutil.copyfile(
                self.arguments.revised_patch_path.name, self.arguments.patch_path
            )
            return

        # "next" handling here.

        # Scenarios with invalid states removed:
        # # | patch_patch exists | .dropped exists | .updated exists | Result
        # 1 | no                 | no              | no              | Copy the input file to the .updated file.  Then compare the updated file
        #                                                            | with this week's train patch (if it exists).
        #                                                            | If different, then done.  If the same, then we no longer need the .updated
        #                                                            | file.  Rename it back to the normal name to reactivate inheritance.
        # 2 | no                 | no              | yes             | Same as scenario 1
        # 3 | no                 | yes             | no              | Remove the .dropped file, then proceed to scenario 1
        # 4 | yes                | no              | no              | Rename patch_file to .updated, then proceed to scenario 1

        dropped = self.arguments.patch_path + ".dropped"
        updated = self.arguments.patch_path + ".updated"

        dropped_exists = os.path.exists(dropped)
        patch_path_exists = os.path.exists(self.arguments.patch_path)

        logger = self.get_logger()

        if dropped_exists:
            # Scenario 3
            logger.info(f"Removing {dropped}")
            self._gitcmd("rm", dropped)

        if patch_path_exists:
            # Scenario 4
            logger.info(f"Renaming inherited {self.arguments.patch_path} to {updated}")
            self._gitcmd("mv", self.arguments.patch_path, updated)

        # Scenario 1
        logger.info(f"Copying {self.arguments.revised_patch_path.name} to {updated}")
        os.makedirs(os.path.dirname(self.arguments.patch_path), exist_ok=True)
        shutil.copyfile(self.arguments.revised_patch_path.name, updated)
        # Preemptively git add the .update file in case it needs to be git mv'd below.
        self._gitcmd("add", updated)

        current_patches_dir = utils.select_latest_patches(
            self.config["patch_path"], before_next=True
        )
        if current_patches_dir:
            corresponding_current_patch = os.path.join(
                current_patches_dir, self.module, self.patch_name
            )

            if os.path.exists(corresponding_current_patch) and filecmp.cmp(
                updated, corresponding_current_patch
            ):
                # The updated file is the same the corresponding patch
                # for this week's train, so reestablish inheritance.
                logger.info(
                    f"{updated} is the same as {corresponding_current_patch}. Renaming to {self.arguments.patch_path} to reestablish inheritance."
                )
                self._gitcmd("mv", updated, self.arguments.patch_path)


@cli.command("remove-patch", primary_deploy_server_only=True)
class RemovePatch(PatchOperationBase):
    """
    Remove one or more security patches and commit the changes

    Supports removing single or multiple patches in a single operation.
    If any patches fail to be removed during batch processing, the command will
    continue processing the remaining patches and exit with a non-zero status.

    Example:
    scap remove-patch --message-body "Remove patches already made public" \\
        /srv/patches/1.42.0-wmf.20/extensions/WikiLambda/01-T123456.patch \\
        /srv/patches/1.42.0-wmf.20/extensions/WikiLambda/02-T123456.patch \\
        /srv/patches/next/extensions/WikiLambda/01-T123456.patch
    """

    @cli.argument(
        "--message-body",
        default=None,
        help="Optional body to add to the commit message",
    )
    @cli.argument(
        "patch_paths",
        nargs="+",
        help="Full path(s) to the security patch(es) to remove",
    )
    def main(self, *extra_args):
        with self.lock_mediawiki_staging(reason="Removing security patches"):
            return self._run_patch_operation(*extra_args)

    def _run_patch_operation(self, *extra_args):
        self.setup_patch_environment()
        logger = self.get_logger()
        patches_path = self.config["patch_path"]

        # Update next patches at the start to ensure consistent state and collect auto-removed paths
        auto_removed_paths = set(update_next_patches(patches_path, logger))

        patches_by_version = {}
        failed_patches = []
        successful_patches = []

        # First pass: validate and group patches
        for patch_path in self.arguments.patch_paths:
            try:
                patch_info = self._parse_patch_path(patch_path)
                version = patch_info["version"]

                if version not in patches_by_version:
                    patches_by_version[version] = []
                patches_by_version[version].append(patch_info)

            except Exception as e:
                logger.error(f"Failed to parse patch path {patch_path}: {e}")
                failed_patches.append((patch_path, str(e)))

        # Second pass: process patches by version
        for version, patches in patches_by_version.items():
            try:
                version_dir = os.path.join(patches_path, version)

                # Ensure target version directory exists
                if not os.path.isdir(version_dir):
                    raise Exception(
                        f"Directory for version {version} does not exist. "
                        f"Cannot remove patches from a non-existent version."
                    )

                # Process each patch in this version
                for patch_info in patches:
                    # If this path was auto-removed during synchronization, count it as a success
                    if patch_info["path"] in auto_removed_paths:
                        logger.info(
                            f"{patch_info['path']} was already removed during synchronization."
                        )
                        successful_patches.append(patch_info)
                        continue
                    try:
                        self._remove_single_patch(patch_info, logger)
                        successful_patches.append(patch_info)
                    except Exception as e:
                        logger.error(
                            f"Failed to remove patch {patch_info['path']}: {e}"
                        )
                        failed_patches.append((patch_info["path"], str(e)))

            except Exception as e:
                logger.error(
                    f"Failed to process one or more patches for version {version}: {e}"
                )
                for patch_info in patches:
                    failed_patches.append((patch_info["path"], str(e)))

        # Commit changes if any successful operations occurred
        self._gitcmd("add", "--all")
        if not git_is_clean(patches_path):
            commit_message = self._create_commit_message(successful_patches)
            self._gitcmd("commit", "-m", commit_message)
        else:
            logger.info("No patches were changed. Nothing to commit.")

        # Report results
        if failed_patches:
            logger.error(
                f"Failed to remove {len(failed_patches)} {utils.pluralize('patch', len(failed_patches))}:"
            )
            for patch_path, error in failed_patches:
                logger.error(f"  {patch_path}: {error}")

        if successful_patches:
            logger.info(
                f"Successfully removed {len(successful_patches)} {utils.pluralize('patch', len(successful_patches))}:"
            )
            for patch_info in successful_patches:
                logger.info(f"  {patch_info['path']}")

        # Exit with non-zero status if any patches failed
        if failed_patches:
            return 1

        return 0

    def _remove_single_patch(self, patch_info, logger):
        """Remove a single patch, handling both regular and 'next' versions."""
        patch_path = patch_info["path"]
        version = patch_info["version"]

        if version != "next":
            # Simple case: just remove the patch file
            self._gitcmd("rm", patch_path)
            logger.info(f"Removed {patch_path}")
            return

        # "next" handling - more complex logic for .dropped/.updated files

        # Scenarios with invalid states removed:
        # patch_patch exists | .dropped exists | .updated exists | Result
        # no                 | no              | no              | Error: f"{patch_path} does not exist"
        # no                 | no              | yes             | The user wants to block a previously updated patch. Rename .updated to .dropped.
        # no                 | yes             | no              | Error: f"{patch_path} has already been dropped"
        # yes                | no              | no              | The user wants to block an inherited patch.  Rename patch_file to .dropped.

        dropped = patch_path + ".dropped"
        updated = patch_path + ".updated"

        (
            dropped_exists,
            updated_exists,
            patch_path_exists,
        ) = self._sanity_check_next_patch_state(patch_path)

        if patch_path_exists:
            # The user wants to drop an inherited patch. (4th scenario)
            logger.info(f"Renaming {patch_path} to {dropped}")
            self._gitcmd("mv", patch_path, dropped)
            return

        if not dropped_exists and not updated_exists:
            # (1st scenario)
            raise Exception(f"{patch_path} does not exist")

        if dropped_exists:
            # (3rd scenario)
            raise Exception(f"{patch_path} has already been dropped")

        assert updated_exists
        # (2nd scenario)
        # The user wants to block a previously updated patch. Rename .updated to .dropped.
        logger.info(f"Renaming {updated} to {dropped}")
        self._gitcmd("mv", updated, dropped)

    def _create_commit_message(self, successful_patches):
        """Create a comprehensive commit message for the batch operation."""
        base_message = f"Scap remove-patch: removed {len(successful_patches)} {utils.pluralize('patch', len(successful_patches))}"

        if self.arguments.message_body:
            base_message += f"\n\n{self.arguments.message_body}"

        # Group patches by version for better commit message organization
        by_version = {}
        for patch_info in successful_patches:
            version = patch_info["version"]
            if version not in by_version:
                by_version[version] = []
            by_version[version].append(
                f"{patch_info['module']}/{patch_info['patch_name']}"
            )

        base_message += "\n\nRemoved patches:"
        for version in sorted(by_version.keys()):
            base_message += f"\n{version}:"
            for patch in sorted(by_version[version]):
                base_message += f"\n  - {patch}"

        return base_message


def get_tickets_from_content(content: str) -> list[str]:
    """Extract ticket numbers from the "Bug:" lines of the patch commit message."""
    # Only look in the part before the first diff
    commit_msg = re.split(r"^diff --git", content, flags=re.M)[0]
    # Only accept "Bug:" trailers. A task number in the body of the message can
    # be a reference to different work.
    return re.findall(r"^Bug: (T\d+)[ \t]*$", commit_msg, flags=re.M)


def fix_subject_line(patch_path: str) -> None:
    """Ensure patch subject line has SECURITY: prefix using regex substitution."""
    with open(patch_path) as f:
        content = f.read()

    # Matches 'Subject: [PATCH] ...' and captures the actual subject
    pattern = r"(Subject: \[PATCH\] )(.*)"
    match = re.search(pattern, content)
    if not match:
        return

    _, subject = match.groups()
    new_subject = subject

    if subject.startswith("[SECURITY] "):
        new_subject = "SECURITY: " + subject[len("[SECURITY] ") :]
    elif "SECURITY" not in subject:
        new_subject = "SECURITY: " + subject

    if new_subject != subject:
        # Use a function as the replacement. A replacement string gets escape
        # processing, and a backslash in the subject causes an error.
        with open(patch_path, "w") as f:
            f.write(
                re.sub(pattern, lambda m: m.group(1) + new_subject, content, count=1)
            )


def get_next_patch_number(patches_dir: str) -> str:
    """Get the next available zero-padded patch number."""
    # Find all files starting with two digits followed by a dash
    patch_files = [
        os.path.basename(f)
        for f in glob.glob(os.path.join(patches_dir, "[0-9][0-9]-*.patch"))
    ]
    if not patch_files:
        return "01"

    last_num = max(int(f.split("-")[0]) for f in patch_files)
    return str(last_num + 1).zfill(2)


# The patch directories that apply-patches reads (see SecurityPatches._populate)
SECURITY_PATCH_REPO_RE = re.compile(r"^(core|vendor|(extensions|skins)/[^/]+)$")


@cli.command(
    "deploy-security-patch",
    help="Add a security patch to the patches repository, apply it and deploy it",
    primary_deploy_server_only=True,
    require_tty_multiplexer=True,
)
class DeploySecurityPatch(PatchOperationBase):
    """
    Add a security patch to the patches repository, apply it and deploy it

    For each selected version, this command copies the patch file into the
    patches directory and applies the patch to the staged MediaWiki code. If
    the patch applies and passes the PHP lint, the command commits it to the
    patches repository. If not, the command removes the copy, puts the staged
    code back to its initial state and stops. A failure for one version also
    undoes the versions before it. When all versions are done, the command
    asks for approval and deploys the code with sync-world. If sync-world
    rolls back the deployment, the command removes the patch from the staged
    code and from the patches repository.

    Use --repo to select the repository and --version to select one version.
    If you do not give --repo, the command asks for the repository. If you do
    not give --version, the command uses all of the active versions.

    The patches directory is /srv/patches. To use a different directory,
    add -Dpatch_path:/somewhere to the command line.

    Example usage:
    scap deploy-security-patch --repo core /home/jdoe/T123456.patch

    scap deploy-security-patch --repo extensions/WikiLambda \\
        --version 1.42.0-wmf.20 /home/jdoe/T123456.patch
    """

    @cli.argument("patch", help="Path to the patch file to deploy")
    @cli.argument(
        "--repo",
        help="Repository name (core, vendor, extensions/<name> or skins/<name>)",
        default=None,
    )
    @cli.argument(
        "--version",
        help="Version to apply the patch to (e.g., 1.43.0-wmf.5). Defaults to all active versions.",
        default=None,
        type=lambda arg: utils.version_argument_parser(arg, allow_auto=False),
    )
    def main(self, *extra_args):
        patch_path = os.path.abspath(self.arguments.patch)
        if not os.path.exists(patch_path):
            utils.abort(f"Patch file not found: {patch_path}")

        with open(patch_path) as f:
            tickets = get_tickets_from_content(f.read())
        if not tickets:
            utils.abort('No "Bug: T#####" line found in patch, exiting')

        primary_ticket = tickets[0]
        self.get_logger().info(f'Found ticket(s): {", ".join(tickets)}')

        repo = self._get_repository()

        versions = self._get_versions()
        if not versions:
            utils.abort("No versions selected")

        # Make sure that each staged checkout exists before any change occurs
        for version in versions:
            staging_repo_dir = self._get_staging_repo_dir(version, repo)
            if not os.path.isdir(staging_repo_dir):
                utils.abort(f"Directory not found: {staging_repo_dir}")

        fix_subject_line(patch_path)

        self.get_logger().info(f'Will apply patch to versions: {", ".join(versions)}')

        sync_message = (
            f'Security patch {primary_ticket} deployed for {", ".join(tickets)}'
        )

        # The backport lock keeps backports out until the deployment is done.
        # The staging lock keeps other changes out of /srv/patches while the
        # patches change. Release the staging lock before sync-world, because
        # sync-world gets the same lock.
        with self.lock(lock.BACKPORT_LOCK_FILE, reason=sync_message):
            with self.lock_mediawiki_staging(reason="Deploying security patches"):
                self.setup_patch_environment()
                patches_head_before = git.sha(self.config["patch_path"], "HEAD")
                staged_heads = self._add_patch_to_versions(
                    patch_path, primary_ticket, versions, repo, patches_head_before
                )
                patches_head_after = git.sha(self.config["patch_path"], "HEAD")

            try:
                self.prompt_for_approval_or_exit(
                    "Patches are applied and linted. Continue with sync?",
                    "Sync cancelled. Removing the patch from staging and the patches repository.",
                )
            except SystemExit:
                with self.lock_mediawiki_staging(reason="Undoing security patch"):
                    self._undo_deployment(
                        staged_heads, patches_head_before, patches_head_after
                    )
                raise

            try:
                self.scap_check_call(
                    ["sync-world", "--pause-after-testserver-sync", sync_message]
                )
            except subprocess.CalledProcessError as e:
                if e.returncode == main.ROLLED_BACK_STATUS:
                    with self.lock_mediawiki_staging(reason="Undoing security patch"):
                        self._undo_deployment(
                            staged_heads, patches_head_before, patches_head_after
                        )
                    utils.abort("The deployment was rolled back")
                raise
        return 0

    def _get_repository(self) -> str:
        """Determine which repository to apply patch to.

        Returns:
            Repository name (e.g., 'core', 'extensions/VisualEditor', 'skins/Vector')
        """
        if self.arguments.repo:
            repo = self.arguments.repo
        else:
            repo = self._prompt_for_repository()

        if not SECURITY_PATCH_REPO_RE.match(repo):
            utils.abort(
                f'Repository "{repo}" is not valid. Use core, vendor, '
                "extensions/<name> or skins/<name>."
            )
        return repo

    def _prompt_for_repository(self) -> str:
        choice = self.prompt_choices(
            "Repository type?",
            {"core": "c", "extension": "e", "skin": "s"},
            "c",
        )

        if choice == "c":
            return "core"

        if choice == "e":
            name = self.input_line("Extension name: ").strip()
            if not name:
                utils.abort("No extension name supplied")
            return f"extensions/{name}"

        name = self.input_line("Skin name: ").strip()
        if not name:
            utils.abort("No skin name supplied")
        return f"skins/{name}"

    def _get_versions(self) -> list[str]:
        """Determine which versions to apply patch to.

        Returns:
            List of version strings (e.g., ['1.43.0-wmf.5', '1.43.0-wmf.6'])
        """
        if self.arguments.version:
            return [self.arguments.version]

        return self.active_wikiversions("stage")

    def _get_staging_repo_dir(self, version: str, repo: str) -> str:
        """Get the staged checkout that the patches of `repo` apply to."""
        version_dir = os.path.join(self.config["stage_dir"], f"php-{version}")
        if repo == "core":
            return version_dir
        return os.path.join(version_dir, repo)

    def _add_patch_to_versions(
        self,
        patch_path: str,
        primary_ticket: str,
        versions: list[str],
        repo: str,
        patches_head_before: str,
    ) -> dict[str, str]:
        """Add the patch to each version. If one version fails, undo all of them.

        Returns:
            The HEAD of each staged checkout before the apply, by directory
        """
        staged_heads = {}
        try:
            for version in versions:
                staging_repo_dir = self._get_staging_repo_dir(version, repo)
                head_before_apply = git.sha(staging_repo_dir, "HEAD")
                self._add_patch_for_version(patch_path, primary_ticket, version, repo)
                staged_heads[staging_repo_dir] = head_before_apply
        except BaseException:
            self._reset_staged_checkouts(staged_heads)
            self._gitcmd("reset", "--hard", patches_head_before)
            self.get_logger().error(
                f"Reset {self.config['patch_path']} to {patches_head_before}."
            )
            raise
        return staged_heads

    def _undo_deployment(
        self,
        staged_heads: dict[str, str],
        patches_head_before: str,
        patches_head_after: str,
    ) -> None:
        """Remove the patch from staging and /srv/patches after a declined or rolled back sync."""
        logger = self.get_logger()
        self._reset_staged_checkouts(staged_heads)

        patches_dir = self.config["patch_path"]
        # Do not remove changes that another operation made after this one
        if git.sha(patches_dir, "HEAD") == patches_head_after and git_is_clean(
            patches_dir
        ):
            self._gitcmd("reset", "--hard", patches_head_before)
            logger.warning(f"Reset {patches_dir} to {patches_head_before}.")
        else:
            logger.warning(
                f"{patches_dir} changed after the patch was committed. "
                "Remove the patch from it manually."
            )

    def _reset_staged_checkouts(self, staged_heads: dict[str, str]) -> None:
        for staging_repo_dir, head_before_apply in staged_heads.items():
            gitcmd("reset", "--hard", head_before_apply, cwd=staging_repo_dir)
            self.get_logger().warning(
                f"Reset {staging_repo_dir} to {head_before_apply}."
            )

    def _add_patch_for_version(
        self, patch_path: str, primary_ticket: str, version: str, repo: str
    ) -> None:
        """Copy the patch for one version, apply it, lint it and commit it.

        If a step before the commit fails, remove the copy of the patch and
        put the staged code back to its initial state.
        """
        patches_dir = os.path.join(self.config["patch_path"], version, repo)
        os.makedirs(patches_dir, exist_ok=True)

        patch_number = get_next_patch_number(patches_dir)
        new_patch_path = os.path.join(
            patches_dir, f"{patch_number}-{primary_ticket}.patch"
        )

        # Use copyfile and not copy2. The copy must not keep the file mode of
        # the source file, because all users must be able to read the copy.
        shutil.copyfile(patch_path, new_patch_path)
        self.get_logger().info(f"Copied patch to {new_patch_path}")

        staging_repo_dir = self._get_staging_repo_dir(version, repo)
        head_before_apply = git.sha(staging_repo_dir, "HEAD")

        result = Patch(new_patch_path, ".").apply(
            staging_repo_dir,
            True,
            lambda line: self.output_line(line, sensitive=True),
        )
        if result == ALREADY_APPLIED:
            os.remove(new_patch_path)
            utils.abort(
                f"The patch is already applied in {staging_repo_dir}. "
                f"Removed {new_patch_path}."
            )
        if result != APPLIED:
            os.remove(new_patch_path)
            utils.abort(
                f"Failed to apply the patch to {staging_repo_dir} "
                f"({KNOWN_RESULTS[result]}). Removed {new_patch_path}."
            )

        try:
            self._lint_patched_files(new_patch_path, staging_repo_dir)
        except BaseException:
            self._undo_patch_for_version(
                new_patch_path, staging_repo_dir, head_before_apply
            )
            raise

        commit_msg = f"Add patch for {primary_ticket} on version {version}"
        try:
            self._gitcmd(
                "add", os.path.relpath(new_patch_path, self.config["patch_path"])
            )
            self._gitcmd("commit", "-m", commit_msg)
        except FailedCommand as e:
            # Log the error first. If the undo also fails, its error replaces
            # this error.
            self.get_logger().error(f"Failed to commit patch: {e}")
            self._undo_patch_for_version(
                new_patch_path, staging_repo_dir, head_before_apply
            )
            utils.abort(f"Failed to commit patch: {e}")
        self.get_logger().info(f"Committed patch to git: {commit_msg}")

    def _undo_patch_for_version(
        self, new_patch_path: str, staging_repo_dir: str, head_before_apply: str
    ) -> None:
        """Put the staged code back to its initial state and remove the copy."""
        gitcmd("reset", "--hard", head_before_apply, cwd=staging_repo_dir)
        # Remove the copy from the index, because "git add" can occur before
        # the failure. This command has no effect on a file that is not added.
        self._gitcmd(
            "reset",
            "-q",
            "HEAD",
            "--",
            os.path.relpath(new_patch_path, self.config["patch_path"]),
        )
        os.remove(new_patch_path)
        self.get_logger().error(
            f"Reset {staging_repo_dir} to {head_before_apply} and removed {new_patch_path}."
        )

    def _lint_patched_files(self, patch_path: str, staging_repo_dir: str) -> None:
        """Check the PHP syntax of the files that the patch changes.

        Raises SystemExit if the lint fails.
        """
        php_files = [
            filename
            for filename in Patch(patch_path, ".")._affected_files(staging_repo_dir)
            if filename.endswith((".php", ".inc")) and os.path.exists(filename)
        ]
        if php_files:
            lint.check_valid_syntax(self, php_files, utils.cpus_for_jobs())


def update_next_patches(patches_dir: str, logger, dry_run: bool = False) -> list[str]:
    """
    Synchronize "next" patches with the most recent version directory.

    This function updates the "next" patches directory to match the latest
    patches from the most recent available version. It performs two phases:

    1. ADD PHASE: Copies patches from the source to next/ if they don't already
       exist there (as regular files, .dropped, or .updated files)

    2. REMOVAL PHASE: Removes patches from next/ that no longer exist in the
       source directory

    Args:
        patches_dir: Root patches directory (e.g., /srv/patches)
        logger: Logger instance for output
        dry_run: If True, only log what would be done without making changes

    Note: This function commits changes to git if any modifications are made.

    Returns:
        A list of full paths (within the next/ directory) for patches that were
        removed during the synchronization. If dry_run is True, an empty list is
        returned since no changes are performed.
    """
    if not git_is_clean(patches_dir):
        utils.abort(f"git is not clean: {patches_dir}")

    next_patches_dir = os.path.join(patches_dir, "next")
    source_patches_dir = utils.select_latest_patches(patches_dir, before_next=True)
    if not source_patches_dir:
        return []

    dry_run_prefix = "DRY-RUN: " if dry_run else ""
    logger.info(
        f"{dry_run_prefix}Updating patches in {next_patches_dir} from {source_patches_dir}"
    )
    source_patches = SecurityPatches(source_patches_dir)
    adds: list[str] = []
    removes: list[str] = []

    # Add phase
    for patch in source_patches:
        source_path = patch.path()
        source_rel = os.path.relpath(source_path, source_patches_dir)
        target_path = os.path.join(next_patches_dir, source_rel)

        dropped = target_path + ".dropped"
        updated = target_path + ".updated"
        if os.path.exists(dropped):
            logger.info(f"Skipping {source_rel} since {dropped} exists")
            continue
        if os.path.exists(updated):
            logger.info(f"Skipping {source_rel} since {updated} exists")
            continue

        if os.path.exists(target_path) and filecmp.cmp(source_path, target_path):
            logger.info(f"Skipping {source_rel} since it is identical to {target_path}")
            continue

        if dry_run:
            logger.info(f"Would copy {source_rel} to {target_path}")
        else:
            logger.info(f"Copying {source_rel} to {target_path}")
            os.makedirs(os.path.dirname(target_path), exist_ok=True)
            shutil.copyfile(source_path, target_path)
            adds.append(target_path)

    # Removal phase
    target_patches = SecurityPatches(next_patches_dir)
    for patch in target_patches:
        path = patch.path()
        if path.endswith(".dropped") or path.endswith(".updated"):
            continue
        path_rel = os.path.relpath(path, next_patches_dir)
        if source_patches.find(path_rel):
            continue
        source_path = os.path.join(source_patches_dir, path_rel)
        if dry_run:
            logger.info(f"Would remove {path} since {source_path} no longer exists")
        else:
            logger.info(f"Removing {path} since {source_path} no longer exists")
            removes.append(path)

    if adds:
        gitcmd("add", *adds, cwd=next_patches_dir)
    if removes:
        gitcmd("rm", *removes, cwd=next_patches_dir)

    if git_is_clean(patches_dir):
        logger.info(f"{next_patches_dir} is up-to-date")
        return removes

    commit_message = "Patches updated by scap update-next-patches\n\n"
    if adds:
        patches = utils.pluralize("patch", len(adds))
        commit_message += f"{len(adds)} {patches} copied from {source_patches_dir} to {next_patches_dir}\n"
    if removes:
        patches = utils.pluralize("patch", len(removes))
        commit_message += f"{len(removes)} {patches} removed from {next_patches_dir}\n"

    git.set_env_vars_for_user()
    gitcmd(
        "commit",
        "-m",
        commit_message,
        cwd=next_patches_dir,
    )
    logger.info("Committed the changes")
    return removes


def finalize_next_patches(next_patches_dir: str, logger, dry_run: bool = False):
    logger.info(f"Finalizing {next_patches_dir}")

    if not git_is_clean(next_patches_dir):
        utils.abort(f"git is not clean: {next_patches_dir}")

    patches = SecurityPatches(next_patches_dir)
    finalized_patch_paths = []
    for patch in patches:
        patch_path = patch.path()
        if patch_path.endswith(".dropped"):
            if dry_run:
                logger.info(f"Would remove {patch_path}")
            else:
                logger.info(f"Removing {patch_path}")
                gitcmd("rm", patch_path, cwd=next_patches_dir)
        elif patch_path.endswith(".updated"):
            new_path = patch_path[: -len(".updated")]
            if dry_run:
                logger.info(f"Would rename {patch_path} to {new_path}")
            else:
                logger.info(f"Renaming {patch_path} to {new_path}")
                gitcmd("mv", patch_path, new_path, cwd=next_patches_dir)
            finalized_patch_paths.append(new_path)
        else:
            finalized_patch_paths.append(patch_path)

    renumber_patches(finalized_patch_paths, next_patches_dir, logger, dry_run)

    if not git_is_clean(next_patches_dir):
        git.set_env_vars_for_user()
        gitcmd("commit", "-m", "Finalized next patches", cwd=next_patches_dir)

    logger.info(f"Done finalizing {next_patches_dir}")


def renumber_patches(
    patch_paths: list[str], patches_dir: str, logger, dry_run: bool = False
):
    """
    Renames patches with `git mv` so that the patches in each directory are
    numbered sequentially starting at 01. A directory starting off with
    03-T1.patch, 03-T2.patch and 05-T3.patch would end up with 01-T1.patch,
    02-T2.patch and 03-T3.patch.
    Files without a number are left alone.
    """
    patches_by_dir = defaultdict(list)
    for patch_path in patch_paths:
        m = re.fullmatch(NUMBERED_PATCH_NAME_RE, os.path.basename(patch_path))
        if m:
            patches_by_dir[os.path.dirname(patch_path)].append(
                (int(m[1]), m[2], patch_path)
            )

    renames = []
    for dirname, patches in patches_by_dir.items():
        for new_number, (_, name, patch_path) in enumerate(sorted(patches), start=1):
            new_path = os.path.join(dirname, f"{new_number:02d}-{name}")
            if new_path != patch_path:
                renames.append((patch_path, new_path))

    if dry_run:
        for patch_path, new_path in renames:
            logger.info(f"Would renumber {patch_path} to {new_path}")
        return

    # A new name can belong to a patch that has not moved yet: with 01-T1,
    # 01-T5 and 02-T5, 01-T5 becomes 02-T5 before 02-T5 becomes 03-T5.
    for patch_path, new_path in renames:
        logger.info(f"Renumbering {patch_path} to {new_path}")
        gitcmd("mv", patch_path, f"{new_path}.renumbering", cwd=patches_dir)
    for _, new_path in renames:
        gitcmd("mv", f"{new_path}.renumbering", new_path, cwd=patches_dir)


@cli.command("update-next-patches", primary_deploy_server_only=True)
class UpdateNextPatches(cli.Application):
    """
    Synchronize "next" patches from the latest live patches
    """

    @cli.argument(
        "--dry-run",
        "-n",
        action="store_true",
        help="Say what would happen without performing the actions",
        required=False,
    )
    def main(self, *extra_args):
        os.umask(self.config["umask"])
        logger = self.get_logger()
        patches_dir = self.config["patch_path"]
        with self.lock_mediawiki_staging(reason="Updating next patches"):
            update_next_patches(patches_dir, logger, self.arguments.dry_run)


@cli.command("finalize-next-patches", primary_deploy_server_only=True)
class FinalizeNextPatches(cli.Application):
    """
    Finalize "next" patches

    Finalize "next" patches by deleting .dropped patches and removing the
    .updated suffix from patch files. Then the patches in each directory are
    renumbered from 01 to close gaps left by dropped patches.
    """

    @cli.argument(
        "--dry-run",
        "-n",
        action="store_true",
        help="Say what would happen without performing the actions",
        required=False,
    )
    def main(self, *extra_args):
        os.umask(self.config["umask"])
        logger = self.get_logger()
        patches_dir = self.config["patch_path"]
        next_patches_dir = os.path.join(patches_dir, "next")
        if not os.path.exists(next_patches_dir):
            raise SystemExit(f"{next_patches_dir} does not exist")
        with self.lock_mediawiki_staging(reason="Finalizing next patches"):
            finalize_next_patches(next_patches_dir, logger, self.arguments.dry_run)


class SecurityPatches:
    """A list of security patches."""

    def __init__(self, root):
        """
        `root` will be something like /srv/patches/1.45.0-wmf.7
        """
        self.root = root
        self._patches = self._populate(root)

    def _populate(self, root):
        core = os.path.abspath(os.path.join(root, "core"))
        exts = os.path.abspath(os.path.join(root, "extensions"))
        skins = os.path.abspath(os.path.join(root, "skins"))
        vendor = os.path.abspath(os.path.join(root, "vendor"))

        patches = []

        simples = [(core, "."), (vendor, "vendor")]
        for dirname, relative in simples:
            if os.path.exists(dirname):
                for filename in os.listdir(dirname):
                    patch_pathname = os.path.join(dirname, filename)
                    patches.append(Patch(patch_pathname, relative))

        extradirs = []
        if os.path.exists(exts):
            extradirs.append(exts)
        if os.path.exists(skins):
            extradirs.append(skins)

        for extradir in extradirs:
            basename = os.path.basename(extradir)
            for subdir in os.listdir(extradir):
                dirname = os.path.join(extradir, subdir)
                for filename in utils.find_regular_files(dirname):
                    component = os.path.join(basename, subdir)
                    patch_path = os.path.join(dirname, filename)

                    # git_am_working_directory will be the cwd of git am.
                    #
                    # Often this will have the same value as `component`,
                    # BUT if there is a submodule in a component, then
                    # git_am_working_directory will be different than `component`.
                    #
                    # This lets submodule patches live in extensions/skins
                    # directories using the same relative path as the submodule.
                    #
                    # e.g., /srv/patches/<v>/extensions/SomeExtension/a/b/c.patch
                    # will be applied in like this:
                    # git -C /srv/mediawiki/<v>/extensions/SomeExtension/a/b \
                    #   am /srv/patches/<v>/extensions/SomeExtension/a/b/c.patch
                    #
                    # Instead of:
                    # git -C /srv/mediawiki/<v>/extensions/SomeExtension \
                    #  am /srv/patches/<v>/extensions/SomeExtension/a/b/c.patch
                    git_am_working_directory = os.path.join(
                        component, os.path.dirname(filename)
                    )
                    patches.append(Patch(patch_path, git_am_working_directory))

        return list(sorted(patches, key=lambda p: p.path()))

    def __iter__(self) -> Iterator["Patch"]:
        for patch in self._patches:
            yield patch

    def __len__(self):
        return len(self._patches)

    def find(self, relpath) -> Optional["Patch"]:
        for patch in self._patches:
            patch_rel = os.path.relpath(patch.path(), self.root)
            if patch_rel == relpath:
                return patch
        return None

    def get_pre_patch_state(self, srcroot) -> dict:
        """
        Returns a dictionary representing the state (mtime and hash) of each file
        affected by security patches.   This is expected to be called before
        scap prep auto does any modifications to the mediawiki checkouts.
        This information should be passed to fix_mtimes() after patches are applied.
        """

        res = {}
        for patch in self:
            res.update(patch.get_pre_patch_state(srcroot))
        return res

    @staticmethod
    def fix_mtimes(pre_patch_state):
        """
        This method is expected to be called after security patches have been
        applied.  It reverts the mtime on any patched files if their contents
        haven't changed since get_pre_patch_state() was called.  This is to avoid
        unnecessary mtime-change-triggered operations that might follow (such as
        l10n rebuild).
        """
        for filename in pre_patch_state:
            if os.path.exists(filename):
                new_mtime = os.stat(filename).st_mtime
                new_hash = utils.md5_file(filename)
                old_mtime, old_hash = pre_patch_state[filename]

                if old_mtime != new_mtime and old_hash == new_hash:
                    # mtime changed but contents didn't.  Set it back
                    os.utime(filename, (old_mtime, old_mtime))


class Patch:
    def __init__(self, pathname, relative):
        self._filename = pathname
        self._relative = relative

    def dirname(self):
        return os.path.dirname(self._filename)

    def path(self) -> str:
        return self._filename

    def _affected_files(self, srcroot) -> list:
        res = []
        with open(self.path()) as f:
            for line in f.readlines():
                m = re.match(r"diff --git a/(.*) b/(.*)", line)
                if m:
                    a, b = m[1], m[2]
                    if a != b:
                        with utils.suppress_backtrace():
                            raise Exception(
                                f"Cannot determine the files that security patch {self.path()} changes. "
                                f'The patch has a "diff --git" line with two different paths: a/{a} b/{b}'
                            )
                    res.append(os.path.join(srcroot, self._relative, a))
        return res

    def get_pre_patch_state(self, srcroot):
        state = {}
        for filename in self._affected_files(srcroot):
            if os.path.exists(filename):
                state[filename] = (os.stat(filename).st_mtime, utils.md5_file(filename))
        return state

    def apply(self, srcroot, abort_git_am_on_fail, output_line) -> int:
        srcdir = os.path.join(srcroot, self._relative)
        output_line("Applying patch %s in %s" % (self.path(), srcroot))

        try:
            if not git_is_clean(srcdir):
                output_line("ERROR: git is not clean: %s" % srcdir)
                return GIT_NOT_CLEAN
        except FailedCommand as e:
            output_line("ERROR: while checking if git is clean: %s" % e.stderr)
            return ERROR

        try:
            output = gitcmd("am", "--3way", self.path(), cwd=srcdir)
        except FailedCommand as e:
            output_line("ERROR: git am: %s" % e.stderr)
            if abort_git_am_on_fail:
                try:
                    gitcmd("am", "--abort", cwd=srcdir)
                except Exception:
                    pass
            return FAILED

        if "already applied" in output:
            return ALREADY_APPLIED
        return APPLIED


def git_is_clean(dirname):
    output = gitcmd("status", "--ignore-submodules", cwd=dirname)
    return "working tree clean" in output
