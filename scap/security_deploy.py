# -*- coding: utf-8 -*-
"""
scap.security_deploy
~~~~~~~~~~~~~~~~~~~~~~~~~~~
Deploy security patches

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

import json
import os
import re
import shutil
import subprocess
import sys
from typing import List
from pathlib import Path
from scap import cli


def get_tickets_from_patch(patch_path: str) -> List[str]:
    """Extract ticket numbers from the commit message part of the patch."""
    content = Path(patch_path).read_text()
    # Only look in the part before the first diff
    commit_msg = re.split(r"^diff --git", content, flags=re.M)[0]
    return re.findall(r"\bT\d+\b", commit_msg)


def get_sync_path_from_patch(patch_path: str) -> str:
    """Extract the most common path from patch to use for sync."""
    content = Path(patch_path).read_text()

    # Regex to find all files modified in the patch
    files = re.findall(r"^diff --git a/(.+?) b/(.+?)(?:\s|$)", content, re.M)
    # Filter for valid file paths (ignoring tests and null devices)
    paths = [f[0] for f in files if f[0] == f[1] and not f[0].startswith("tests/")]

    if not paths:
        return ""
    if len(paths) == 1:
        return paths[0]

    try:
        # Returns the longest common sub-path (directory)
        return os.path.commonpath(paths)
    except ValueError:
        return ""


def fix_subject_line(patch_path: str) -> None:
    """Ensure patch subject line has SECURITY: prefix using regex substitution."""
    path = Path(patch_path)
    content = path.read_text()

    # Matches 'Subject: [PATCH] ...' and captures the actual subject
    pattern = r"(Subject: \[PATCH\] )(.*)"
    match = re.search(pattern, content)
    if not match:
        return

    prefix, subject = match.groups()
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
        result = subprocess.run(
            ["git", "config", key], cwd=repo_path, capture_output=True
        )
        if result.returncode != 0:
            sys.exit(f"git {key} is not set in {repo_path}. Please configure it.")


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
)
class DeploySecurityPatch(cli.Application):
    """Scap subcommand to deploy security patches"""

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
    )
    def main(self, *extra_args):
        """Main entry point for deploy-security-patch command."""

        # Validate patch file exists
        patch_path = os.path.abspath(self.arguments.patch)
        if not os.path.exists(patch_path):
            sys.exit(f"Patch file not found: {patch_path}")

        # Extract information from patch
        tickets = get_tickets_from_patch(patch_path)
        if not tickets:
            sys.exit("No ticket (T#####) found in patch, exiting")

        primary_ticket = tickets[0]
        self.get_logger().info(f'Found ticket(s): {", ".join(tickets)}')

        # Fix subject line to have proper SECURITY: prefix
        fix_subject_line(patch_path)

        # Determine repository
        repo = self._get_repository()

        # Determine branches to apply to
        branches = self._get_branches()

        if not branches:
            sys.exit("No branches selected")

        self.get_logger().info(f'Will apply patch to branches: {", ".join(branches)}')

        # Store patches and commit to /srv/patches
        patch_path_arg = self.config.get("patch_path", "/srv/patches")

        for branch in branches:
            version = branch.replace("php-", "")
            patches_dir = os.path.join(patch_path_arg, version, repo)

            # Create directory if needed
            os.makedirs(patches_dir, exist_ok=True)

            # Check git status
            check_git_config(patch_path_arg)

            try:
                result = subprocess.run(
                    ["git", "diff", "--quiet"], cwd=patches_dir, capture_output=True
                )
                if result.returncode != 0:
                    sys.exit(
                        f"Git repository in {patches_dir} has uncommitted changes, exiting"
                    )
            except subprocess.CalledProcessError:
                pass  # No changes is fine

            # Get next patch number
            patch_number = get_next_patch_number(patches_dir)
            new_patch_name = f"{patch_number}-{primary_ticket}.patch"
            new_patch_path = os.path.join(patches_dir, new_patch_name)

            # Copy patch file
            shutil.copy2(patch_path, new_patch_path)
             # Apply umask to the existing file mode
            os.chmod(new_patch_path, os.stat(new_patch_path).st_mode & ~self.config["umask"])

            self.get_logger().info(f"Copied patch to {new_patch_path}")

            # Git add and commit
            try:
                subprocess.run(
                    ["git", "add", new_patch_name],
                    cwd=patches_dir,
                    check=True,
                    capture_output=True,
                )

                commit_msg = f"Add patch for {primary_ticket} on branch {version}"
                subprocess.run(
                    ["git", "commit", "-m", commit_msg],
                    cwd=patches_dir,
                    check=True,
                    capture_output=True,
                )

                self.get_logger().info(f"Committed patch to git: {commit_msg}")
            except subprocess.CalledProcessError as e:
                sys.exit(f"Failed to commit patch: {e}")

        # Apply patches using scap apply-patches
        self.get_logger().info("Applying patches...")
        for branch in branches:
            version = branch.replace("php-", "")
            self._apply_patches_for_version(version)

        # Pause before sync
        input(
            "\nPatches applied and linted. Press Enter to continue with sync (or Ctrl-C to abort)..."
        )

        # Always run sync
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
            repo = self.arguments.repo
            # Normalize format
            if repo.startswith("Extension:"):
                repo = "extensions/" + repo[10:]
            elif repo.startswith("Skin:"):
                repo = "skins/" + repo[5:]
            return repo

        # Interactive prompt
        print("\nRepository type:")
        print("  1) core")
        print("  2) extension")
        print("  3) skin")

        while True:
            choice = input("Select repository type [1]: ").strip() or "1"
            if choice == "1":
                return "core"
            elif choice == "2":
                ext_name = input("Extension name: ").strip()
                if ext_name:
                    return f"extensions/{ext_name}"
            elif choice == "3":
                skin_name = input("Skin name: ").strip()
                if skin_name:
                    return f"skins/{skin_name}"
            else:
                print("Invalid choice, please select 1, 2, or 3")

    def _get_branches(self) -> List[str]:
        """Determine which branches to apply patch to.

        Returns:
            List of branch names (e.g., ['php-1.43.0-wmf.5', 'php-1.43.0-wmf.6'])
        """
        if self.arguments.branch:
            branch = self.arguments.branch
            if not branch.startswith("php-"):
                branch = "php-" + branch
            return [branch]

        # Default: Get all active versions from wikiversions.json
        wikiversions_path = os.path.join(
            self.config.get("stage_dir", "/srv/mediawiki-staging"), "wikiversions.json"
        )

        try:
            with open(wikiversions_path, "r") as f:
                versions_json = json.load(f)
                branches = sorted(set(versions_json.values()))
        except FileNotFoundError:
            sys.exit(f"Could not find {wikiversions_path}")

        if not branches:
            sys.exit("No active versions found in wikiversions.json")

        return branches

    def _apply_patches_for_version(self, version: str) -> None:
        """Apply patches for a specific version using scap apply-patches.

        Args:
            version: Version string (e.g., '1.43.0-wmf.5')
        """
        # Run scap apply-patches for this version
        cmd = [
            self.get_script_path(),
            "apply-patches",
            "--train",
            version,
        ]

        # Add any -D defines from current command
        for key, value in self.cli_defines.items():
            cmd.extend(["-D", f"{key}:{value}"])

        self.get_logger().info(f'Running: {" ".join(cmd)}')

        try:
            subprocess.run(cmd, check=True, capture_output=False)
        except subprocess.CalledProcessError as e:
            sys.exit(f"Failed to apply patches for {version}: {e}")

    def _run_sync(self) -> None:
        """Run scap sync-world with pause after testservers."""
        cmd = [self.get_script_path(), "sync-world", "--pause-after-testserver-sync"]

        # Add any -D defines from current command
        for key, value in self.cli_defines.items():
            cmd.extend(["-D", f"{key}:{value}"])

        self.get_logger().info(f'Running: {" ".join(cmd)}')

        try:
            # Run with inherit so output shows in real-time
            subprocess.run(cmd, check=True)
        except subprocess.CalledProcessError as e:
            sys.exit(f"Sync failed: {e}")
