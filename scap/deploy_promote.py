# -*- coding: utf-8 -*-
"""
    scap.deploy_promote
    ~~~~~~~~~~
    Scap command to promote a specified group of wikis to the specified wmf deployment branch (or
    the latest branch if none is specified)

    Example usage: scap deploy-promote group0 1.38.0-wmf.20

    The above command promotes all group0 wikis (testwiki and mediawiki.org)
    to version 1.38.0-wmf.20.

    The behavior associated to deploy-promote used to live in the `tools/release` repository as a
    shellscript. The file history is still available in that repo and can be viewed with:
        git log -- bin/deploy-promote

    Copyright © 2014-2022 Wikimedia Foundation and Contributors.

    This file is part of Scap.

    Scap is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, version 3.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>.
"""
import os
import re
import socket
import subprocess
import time
from functools import partial
from typing import List, Tuple

import requests

from scap import cli, history, interaction, utils, config, git, main, train
from scap.runcmd import FailedCommand, gitcmd

print = partial(print, flush=True)


@cli.command(
    "deploy-promote",
    help="Promote group of wikis to specific/latest wmf deployment branch",
    primary_deploy_server_only=True,
    require_tty_multiplexer=True,
)
class DeployPromote(cli.Application):
    """
    Scap sub-command to promote a specified group of wikis to a specific/latest wmf deployment branch
    """

    logger = None

    group = None
    promote_version = None
    announce_message = None
    commit_message = None
    version_update_change_id = None
    version_update_change_number = None

    @cli.argument(
        "group",
        help="existing group to which you'd like to deploy a new version (testwikis, group0, group1"
        ", or all).",
    )
    @cli.argument(
        "version",
        nargs="?",
        default=None,
        help="version to deploy (ex: 1.36.0-wmf.2). Defaults to the latest version found in"
        ' "<stage_dir>/<wikiversions_filename>". By default "<stage_dir>" is'
        " " + config.DEFAULT_CONFIG["stage_dir"][1],
    )
    @cli.argument("-y", "--yes", action="store_true", help="answer yes to all prompts")
    @cli.argument(
        "--train",
        action="store_true",
        help="First set all wikis to the version specified by --old-version, "
        "then set the new version on all train groups up to and including the target group",
    )
    @cli.argument("--old-version", help="The old train version to be used with --train")
    @cli.argument(
        "--pause-after-testserver-sync",
        action="store_true",
        help="Pause after syncing testservers and prompt the user to confirm to continue syncing",
    )
    @cli.argument(
        "--exclude-wikis",
        help="Wikis to exclude from promotion, separated by commas.",
        default="",
    )
    def main(self, *extra_args):
        self.logger = self.get_logger()

        if self.arguments.train and not self.arguments.old_version:
            utils.abort("--old-version must be used along with --train")

        self.group = self.arguments.group

        self._check_group()
        self._check_user_auth_sock()
        self.gerritssh.assert_authorized()

        sorted_versions = self.active_wikiversions("stage")

        self.promote_version = self.arguments.version or sorted_versions[-1]

        prev_version = "/".join(
            utils.get_group_versions_for_train(
                self.arguments.group, self.config["stage_dir"], self.config["wmf_realm"]
            )
        )

        if not self.arguments.yes and not self._prompt_user_to_approve(prev_version):
            utils.abort("Canceled by user")

        os.umask(self.config["umask"])
        self._update_versions()

    def _check_group(self):
        group_file = "%s/dblists/%s.dblist" % (self.config["stage_dir"], self.group)
        if not os.path.isfile(group_file):
            utils.abort("""group "%s" does not exist""" % group_file)

    def _prompt_user_to_approve(self, prev_version) -> bool:
        if self.arguments.train:
            # FIXME: The generated message isn't pretty
            prompt_message = "Set and deploy these versions:\n"
            v = self.promote_version
            for group in train.GROUPS:
                prompt_message += f"{group}: {v}\n"
                if group == self.group:
                    v = self.arguments.old_version

            prompt_message += "?"
        else:
            prompt_message = "Promote %s from %s to %s" % (
                self.group,
                prev_version,
                self.promote_version,
            )
        return self.prompt_user_for_confirmation(prompt_message)

    def _update_versions(self):
        started = time.time()
        try:
            self._set_messages()

            cmd = ["update-wikiversions", "--no-check"]

            if self.arguments.exclude_wikis != "":
                cmd += ["--exclude", self.arguments.exclude_wikis]

            if self.arguments.train:
                cmd += ["all", self.arguments.old_version]
                for group in train.GROUPS:
                    cmd += [group, self.promote_version]
                    if group == self.group:
                        break
            else:
                cmd += [self.group, self.promote_version]

            self.scap_check_call(cmd)
            self._create_version_update_patch()
            self._sync_versions()
        except BaseException as e:
            self._record_promotion(started, main.failure_outcome(e))
            raise
        self._record_promotion(started, "success")

    def _record_promotion(self, started: float, outcome: str):
        self.metrics.train_promotion_duration.observe(
            time.time() - started, group=self.group, outcome=outcome
        )

    def _create_version_update_patch(self):
        with utils.cd(self.config["stage_dir"]):
            if self._commit_files():
                self.logger.info("Pushing versions update patch")
                change_id, changeno = self._push_patch()
                self._merge_patch(change_id, changeno)
                self.version_update_change_id = change_id
                self.version_update_change_number = changeno
                self.logger.info("Running git pull")
                gitcmd("pull")
                git.tag("scap-prep-point", "HEAD", force=True)

    def _set_messages(self):
        """
        Craft commit message and scap announcement message
        """
        header = "%s to %s" % (self.group, self.promote_version)
        self.commit_message = header
        self.announce_message = header

        try:
            train_info = self.get_current_train_info()
            phabricator_task_id = train_info["task"]
        except Exception as e:
            complaint = f"Failed to automatically retrieve the train task: {e}"
            if not interaction.interactive():
                utils.abort(complaint)

            self.logger.error(complaint)
            phabricator_task_id = self.input_line(
                "Please enter the train blocker Phabricator task id for log messages: "
            )
            if not phabricator_task_id:
                utils.abort("No train blocker task supplied.  Canceling")

        self.commit_message += "\n\nBug: %s" % phabricator_task_id
        self.announce_message += "  refs %s" % phabricator_task_id

    def _commit_files(self) -> bool:
        """
        Returns True if a commit was created, False if not.
        """
        versions_file = utils.get_realm_specific_filename(
            "wikiversions.json", self.config["wmf_realm"]
        )
        files_to_commit = [
            file
            for file in [versions_file, "php"]
            if git.file_has_unstaged_changes(file)
        ]

        if not files_to_commit:
            return False

        gitcmd("add", *files_to_commit)
        gitcmd("commit", "-m", self.commit_message)
        return True

    def _push_patch(self) -> Tuple[str, str]:
        """
        Pushes the commit at HEAD for review and removes it from the local
        branch. Returns its Change-Id line and its change number.
        """
        branch = gitcmd("symbolic-ref", "--short", "HEAD").strip()

        change_id = re.search(r"(?m)Change-Id:.+$", gitcmd("log", "-1")).group()
        try:
            changeno = self.gerritssh.push_and_collect_change_number(
                ".", "operations/mediawiki-config", branch, topic=self.promote_version
            )
        finally:
            gitcmd("reset", "--hard", "HEAD^")

        if changeno is None:
            utils.abort(
                f"Could not find the change number of {change_id} in the push output. "
                "The push to Gerrit may have failed."
            )

        return change_id, changeno

    def _merge_patch(self, change_id, changeno):
        user = utils.get_real_username() + "@" + socket.gethostname()
        self.gerritssh.review(f"{changeno},1", f"Initiated by {user}", "+2")

        # FIXME: Try to consolidate with _wait_for_changes_to_be_merged in backport.py
        with self.reported_status(
            f"Waiting for jenkins to merge change {self._change_url(changeno)}",
            log=True,
        ):
            timeout = self.config["version_update_patch_timeout"]
            start = time.time()
            while not _commit_arrived_to_remote(change_id):
                if time.time() - start > timeout:
                    utils.abort(
                        f"Waited for {timeout} seconds but the patch was not merged"
                    )
                if interaction.have_terminal():
                    print(".", end="", flush=True)
                time.sleep(5)
        print()

    def _change_url(self, changeno) -> str:
        return os.path.join(self.config["gerrit_url"], f"r/{changeno}")

    def _sync_versions(self):
        flags = []
        if self.arguments.pause_after_testserver_sync:
            flags.append("--pause-after-testserver-sync")

        if self.group == "testwikis":
            self.logger.info("Running scap prep auto")
            self.scap_check_call(["prep", "auto"])
            sync_command = "sync-world"
        else:
            sync_command = "sync-wikiversions"

        self.logger.info(f"Running scap {sync_command}")
        try:
            self.scap_check_call([sync_command] + flags + [self.announce_message])
        except subprocess.CalledProcessError as e:
            if (
                e.returncode == main.ROLLED_BACK_STATUS
                and self.version_update_change_id
            ):
                self._revert_version_update_patch()
            raise

        # Group1 day is also the day we sync the php symlink
        if self.config["manage_mediawiki_php_symlink"] and self.group == "group1":
            self.logger.info("Running scap sync-file php")
            self.scap_check_call(["sync-file", "php", self.announce_message])

        self._check_versions()

    def _revert_version_update_patch(self):
        subject = self.commit_message.split("\n")[0]

        self.logger.info(f'The deployment was rolled back. Reverting "{subject}"')
        revert_number = None
        try:
            with utils.cd(self.config["stage_dir"]):
                self._commit_revert()
                self.logger.info("Pushing the revert of the versions update patch")
                revert_id, revert_number = self._push_patch()
                self._merge_patch(revert_id, revert_number)
                self.logger.info("Running git pull")
                gitcmd("pull")
                git.tag("scap-prep-point", "HEAD", force=True)
        # _push_patch() and _merge_patch() stop with utils.abort(), which raises SystemExit.
        except (Exception, SystemExit) as e:
            if revert_number:
                action = f"You must make sure that {self._change_url(revert_number)} is merged"
            else:
                forward_url = self._change_url(self.version_update_change_number)
                action = f"You must revert {forward_url} in Gerrit and merge the revert"
            self.logger.error(f'Could not revert "{subject}": {e}')
            self.metrics.rollback_reverts.inc(
                command="deploy-promote", outcome="failed"
            )
            self.alert(
                f'The revert of "{subject}" failed.\n\n'
                f'MANUAL RECOVERY NEEDED: {action}, then run "scap prep auto".',
                "Acknowledge",
            )
            return

        self.logger.info(f'Reverted "{subject}"')
        self.metrics.rollback_reverts.inc(command="deploy-promote", outcome="reverted")

    def _commit_revert(self):
        commit = gitcmd(
            "log",
            "-1",
            "--format=%H",
            "--fixed-strings",
            f"--grep={self.version_update_change_id}",
        ).strip()
        subject, trailers = self.commit_message.split("\n\n", 1)

        try:
            gitcmd("revert", "--no-commit", commit)
            gitcmd(
                "commit",
                "-m",
                f'Revert "{subject}"\n\nThis reverts commit {commit}.\n\n{trailers}',
            )
        except FailedCommand:
            try:
                gitcmd("revert", "--abort")
            except Exception:
                pass
            raise

    def _check_versions(self):
        check_url = self._get_check_url()
        expected_checkouts = self._expected_checkouts()

        polling_interval = 1  # seconds
        timeout = self._get_check_versions_timeout()

        deadline = time.time() + timeout

        while True:
            reached, actual = self._check_deployment_info(check_url, expected_checkouts)
            self._notify_version_update_result(check_url, reached, actual)

            if reached:
                return

            if time.time() >= deadline:
                # Time ran out.
                utils.abort("Could not verify version update")

            time.sleep(polling_interval)

    # This is a method so that it can be patched during tests
    def _get_check_versions_timeout(self):
        return 10

    def _get_check_url(self) -> str:
        if self.group == "testwikis":
            check_domain = "test.wikipedia.org"
        elif self.group == "group0":
            check_domain = "www.mediawiki.org"
        elif self.group == "group1":
            check_domain = "en.wiktionary.org"
        else:
            check_domain = "en.wikipedia.org"
        return f"https://{check_domain}/w/deployment-info.php"

    def _expected_checkouts(self) -> List[dict]:
        stage_dir = self.config["stage_dir"]
        info = history.read_deployment_info(stage_dir)

        checkouts = info["versions"].get(self.promote_version)
        if checkouts is None:
            utils.abort(
                f"{history.DEPLOYMENT_INFO_FILENAME} in {stage_dir} has no checkouts for version {self.promote_version}"
            )

        return info["common"] + checkouts

    def _check_deployment_info(self, check_url, expected_checkouts) -> Tuple[bool, str]:
        """
        Returns True if the checked wiki is running with the expected checkouts,
        along with a description of what the wiki reports.
        """
        try:
            res = requests.get(check_url, headers={"User-Agent": utils.USER_AGENT})
            res.raise_for_status()
            info = res.json()
        except Exception as e:
            return False, f"Request failed: {e}"

        version = info.get("version")

        if version != self.promote_version:
            return False, str(version)

        if _checkout_set(expected_checkouts) != _checkout_set(
            info.get("checkouts", [])
        ):
            return False, f"{version} with unexpected checkouts"

        return True, str(version)

    def _notify_version_update_result(self, check_url, reached, actual):
        log = self.logger.info if reached else self.logger.error
        log(
            "==================================================\n"
            "Checking version on %s\n"
            "Expected: %s\n"
            "Actual:   %s\n"
            "Result:   %s\n"
            "==================================================",
            check_url,
            self.promote_version,
            actual,
            "SUCCESS" if reached else "FAIL",
        )


def _checkout_set(checkouts) -> set:
    """
    Returns the checkouts as a set, so that two lists can be compared
    regardless of order.
    """
    return {
        (checkout["repo"], checkout.get("branch"), checkout["commit_ref"])
        for checkout in checkouts
    }


def _commit_arrived_to_remote(change_id) -> bool:
    gitcmd("fetch")
    return change_id in gitcmd("log", "HEAD..FETCH_HEAD")
