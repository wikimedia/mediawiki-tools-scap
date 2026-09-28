# -*- coding: utf-8 -*-
"""
scap.security_deploy
~~~~~~~~~~~~~~~~~~~~~~~~~~~
Deploy security patches
Based on the deploy_security.py script by Lucas Werkmeister

Copyright © 2026 Wikimedia Foundation and Contributors.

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
import shutil
from typing import List
from pathlib import Path
from scap import cli, utils
from scap.patches import git_is_clean
from scap.runcmd import gitcmd, FailedCommand


def get_tickets_from_content(content: str) -> List[str]:
    """Extract ticket numbers from the "Bug:" lines of the patch commit message."""
    # Only look in the part before the first diff
    commit_msg = re.split(r"^diff --git", content, flags=re.M)[0]
    # Only accept "Bug:" trailers. A task number in the body of the message can
    # be a reference to different work.
    return re.findall(r"^Bug: (T\d+)[ \t]*$", commit_msg, flags=re.M)


def fix_subject_line(patch_path: str) -> None:
    """Ensure patch subject line has SECURITY: prefix using regex substitution."""
    path = Path(patch_path)
    content = path.read_text()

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
        path.write_text(re.sub(pattern, f"\\1{new_subject}", content, count=1))


def check_git_config(repo_path: str) -> None:
    """Verify git user.name and user.email are configured."""
    for key in ["user.name", "user.email"]:
        try:
            gitcmd("config", key, cwd=repo_path)
        except FailedCommand:
            utils.abort(f"git {key} is not set in {repo_path}. Please configure it.")


def get_next_patch_number(patches_dir: str) -> str:
    """Get the next available zero-padded patch number."""
    p = Path(patches_dir)
    if not p.exists():
        return "01"

    # Find all files starting with two digits followed by a dash
    patch_files = [f.name for f in p.glob("[0-9][0-9]-*.patch")]
    if not patch_files:
        return "01"

    last_num = max(int(f.split("-")[0]) for f in patch_files)
    return str(last_num + 1).zfill(2)


@cli.command(
    "deploy-security-patch",
    help="Deploy a security patch",
    primary_deploy_server_only=True,
    require_tty_multiplexer=True,
)
class DeploySecurityPatch(cli.Application):
    """Deploy a security patch.

    For each selected version, this command copies the patch file into the
    patches directory, then commits it to the patches repository. It then
    applies all of the security patches of that version to the staged
    MediaWiki code. When all versions are done, it deploys the code with
    sync-world.

    Use --repo to select the repository and --branch to select one version.
    If you do not give --repo, the command asks for the repository. If you do
    not give --branch, the command uses all of the active versions.

    The patches directory is /srv/patches. To use a different directory,
    add -Dpatch_path:/somewhere to the command line.
    """

    @cli.argument("patch", help="Path to the patch file to deploy")
    @cli.argument(
        "--repo",
        help="Repository name (e.g., core, extensions/VisualEditor, skins/Vector)",
        default=None,
    )
    @cli.argument(
        "--branch",
        help="Specific branch to apply to (e.g., 1.43.0-wmf.5). Defaults to all active branches.",
        default=None,
        type=lambda arg: utils.version_argument_parser(arg, allow_auto=False),
    )
    def main(self, *extra_args):
        """Main entry point for deploy-security-patch command."""

        # Validate patch file exists
        patch_path = os.path.abspath(self.arguments.patch)
        if not os.path.exists(patch_path):
            utils.abort(f"Patch file not found: {patch_path}")

        os.umask(self.config["umask"])

        # Extract information from patch
        tickets = get_tickets_from_content(Path(patch_path).read_text())
        if not tickets:
            utils.abort('No "Bug: T#####" line found in patch, exiting')

        primary_ticket = tickets[0]
        self.get_logger().info(f'Found ticket(s): {", ".join(tickets)}')

        # Fix subject line to have proper SECURITY: prefix
        fix_subject_line(patch_path)

        # Determine repository
        repo = self._get_repository()

        # Determine branches to apply to
        branches = self._get_branches()

        if not branches:
            utils.abort("No branches selected")

        self.get_logger().info(f'Will apply patch to versions: {", ".join(branches)}')

        # Store patches and commit to the patches repository
        patches_base = self.config["patch_path"]
        check_git_config(patches_base)

        for version in branches:
            patches_dir = os.path.join(patches_base, version, repo)

            if os.path.exists(patches_dir) and not git_is_clean(patches_dir):
                utils.abort(
                    f"Git repository in {patches_dir} has uncommitted changes, exiting"
                )

            os.makedirs(patches_dir, exist_ok=True)

            # Get next patch number
            patch_number = get_next_patch_number(patches_dir)
            new_patch_name = f"{patch_number}-{primary_ticket}.patch"
            new_patch_path = os.path.join(patches_dir, new_patch_name)

            # Copy patch file
            shutil.copy2(patch_path, new_patch_path)

            self.get_logger().info(f"Copied patch to {new_patch_path}")

            # Git add and commit
            try:
                gitcmd("add", new_patch_name, cwd=patches_dir)

                commit_msg = f"Add patch for {primary_ticket} on version {version}"
                gitcmd("commit", "-m", commit_msg, cwd=patches_dir)

                self.get_logger().info(f"Committed patch to git: {commit_msg}")
            except FailedCommand as e:
                utils.abort(f"Failed to commit patch: {e}")

            # Apply patches using scap apply-patches
            self.get_logger().info("Applying patches...")
            self._apply_patches_for_version(version)

        # Pause before sync
        self.input_line(
            "Patches applied and linted. Press Enter to continue with sync (or Ctrl-C to abort)..."
        )

        self._run_sync()

        self.announce(
            f'Security patch {primary_ticket} deployed for {", ".join(tickets)}'
        )
        return 0

    def _get_repository(self) -> str:
        """Determine which repository to apply patch to.

        Returns:
            Repository name (e.g., 'core', 'extensions/VisualEditor', 'skins/Vector')
        """
        if self.arguments.repo:
            return self.arguments.repo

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

    def _get_branches(self) -> List[str]:
        """Determine which versions to apply patch to.

        Returns:
            List of version strings (e.g., ['1.43.0-wmf.5', '1.43.0-wmf.6'])
        """
        if self.arguments.branch:
            return [self.arguments.branch]

        return self.active_wikiversions("stage")

    def _apply_patches_for_version(self, version: str) -> None:
        self.scap_check_call(
            ["apply-patches", "--train", version, "--abort-git-am-on-fail"]
        )

    def _run_sync(self) -> None:
        self.scap_check_call(["sync-world", "--pause-after-testserver-sync"])
