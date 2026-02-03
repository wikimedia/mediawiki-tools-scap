# -*- coding: utf-8 -*-
"""Tests for scap.security_deploy module."""

import json
import os
import shutil
import subprocess
import textwrap
import pytest
from unittest.mock import patch, MagicMock

from scap import security_deploy


def init_git_repo(repo_path):
    """Initialize a git repository with standard test configuration.

    Args:
        repo_path: Path to initialize git repository
    """
    subprocess.run(["git", "init"], cwd=repo_path, check=True, capture_output=True)
    subprocess.run(
        ["git", "config", "user.email", "test@example.com"],
        cwd=repo_path,
        check=True,
        capture_output=True,
    )
    subprocess.run(
        ["git", "config", "user.name", "Test User"],
        cwd=repo_path,
        check=True,
        capture_output=True,
    )


def create_sample_patch(
    with_ticket=True, subject="Subject: [PATCH] Fix issue", files=None
):
    """Refactored to allow multiple files easily."""
    ticket = "Bug: T12345\n" if with_ticket else ""
    files = files or ["includes/Example.php"]

    diffs = []
    for f in files:
        # Black wants the f-string on its own line and the closing paren/strip separated
        diff_content = textwrap.dedent(
            f"""
            diff --git a/{f} b/{f}
            index 1234567..abcdefg 100644
            --- a/{f}
            +++ b/{f}
            @@ -1 +1,2 @@
            + // Modified
            """
        ).strip()
        diffs.append(diff_content)

    header = textwrap.dedent(
        f"""
        From 1234567890abcdef1234567890abcdef12345678 Mon Sep 17 00:00:00 2001
        {subject}

        {ticket}
        """
    ).strip()

    return header + "\n\n" + "\n".join(diffs)


class TestHelperFunctions:
    def test_get_sync_path_from_patch(self, tmp_path):
        patch_file = tmp_path / "test.patch"

        # Case 1: Single file (returns file)
        patch_file.write_text(create_sample_patch(files=["includes/Example.php"]))
        assert (
            security_deploy.get_sync_path_from_patch(str(patch_file))
            == "includes/Example.php"
        )

        # Case 2: Multiple files in same subdir (returns subdir)
        patch_file.write_text(
            create_sample_patch(files=["includes/api/A.php", "includes/api/B.php"])
        )
        assert (
            security_deploy.get_sync_path_from_patch(str(patch_file)) == "includes/api"
        )

        # Case 3: No common path (returns empty string)
        patch_file.write_text(create_sample_patch(files=["A.php", "B.php"]))
        assert security_deploy.get_sync_path_from_patch(str(patch_file)) == ""


class TestDeploySecurityPatchCommand:
    """Test the DeploySecurityPatch command class."""

    @pytest.fixture
    def app(self, tmp_path):
        """Create a DeploySecurityPatch app instance with test configuration."""
        app = security_deploy.DeploySecurityPatch("scap")

        # Set up directory structure
        patches_dir = tmp_path / "patches"
        patches_dir.mkdir()
        init_git_repo(patches_dir)

        stage_dir = tmp_path / "stage"
        stage_dir.mkdir()

        # Create wikiversions.json
        wikiversions = {"testwiki": "php-1.43.0-wmf.5", "enwiki": "php-1.43.0-wmf.6"}
        (stage_dir / "wikiversions.json").write_text(json.dumps(wikiversions))

        app.config = {
            "patch_path": str(patches_dir),
            "stage_dir": str(stage_dir),
        }

        app.cli_defines = {}
        app.get_logger = MagicMock()
        app.announce = MagicMock()
        app.get_script_path = MagicMock(return_value="/usr/bin/scap")

        return app

    @pytest.fixture
    def sample_patch(self, tmp_path):
        """Create a sample patch file."""
        patch_file = tmp_path / "test.patch"
        patch_file.write_text(create_sample_patch(with_ticket=True))
        return str(patch_file)

    def test_subject_line(self, tmp_path):
        """Test that fix_subject_line properly adds SECURITY: prefix"""
        test_cases = [
            # (input_subject, expected_subject_after_fix)
            (
                "Subject: [PATCH] Security issue",
                "Subject: [PATCH] SECURITY: Security issue",
            ),
            (
                "Subject: [PATCH] Fix login bug",
                "Subject: [PATCH] SECURITY: Fix login bug",
            ),
            (
                "Subject: [PATCH] [SECURITY] Fix bug",
                "Subject: [PATCH] SECURITY: Fix bug",
            ),
            (
                "Subject: [PATCH] SECURITY: Already correct",
                "Subject: [PATCH] SECURITY: Already correct",
            ),
        ]

        for idx, (input_subject, expected_subject) in enumerate(test_cases):
            patch_file = tmp_path / f"test{idx}.patch"
            patch_file.write_text(
                create_sample_patch(with_ticket=True, subject=input_subject)
            )

            # Call fix_subject_line to modify the file
            security_deploy.fix_subject_line(str(patch_file))

            # Read the modified content
            patch_content = patch_file.read_text()

            # Check that the expected subject is in the content
            assert (
                expected_subject in patch_content
            ), f"Test case {idx} failed: expected '{expected_subject}' in {patch_content}"

    def test_get_repository_from_arg(self, app):
        """Test getting repository from command argument."""
        app.arguments = MagicMock()
        app.arguments.repo = "core"

        repo = app._get_repository()
        assert repo == "core"

    def test_get_repository_extension_format(self, app):
        """Test normalizing Extension: format."""
        app.arguments = MagicMock()
        app.arguments.repo = "Extension:VisualEditor"

        repo = app._get_repository()
        assert repo == "extensions/VisualEditor"

    def test_get_repository_skin_format(self, app):
        """Test normalizing Skin: format."""
        app.arguments = MagicMock()
        app.arguments.repo = "Skin:Vector"

        repo = app._get_repository()
        assert repo == "skins/Vector"

    def test_get_branches_from_arg(self, app):
        """Test getting branches from command argument."""
        app.arguments = MagicMock()
        app.arguments.branch = "1.43.0-wmf.5"

        branches = app._get_branches()
        assert branches == ["php-1.43.0-wmf.5"]

    def test_get_branches_normalizes(self, app):
        """Test that branch names are normalized with php- prefix."""
        app.arguments = MagicMock()
        app.arguments.branch = "1.43.0-wmf.5"

        branches = app._get_branches()
        assert branches == ["php-1.43.0-wmf.5"]

    def test_get_branches_already_normalized(self, app):
        """Test that branch names with php- prefix are not double-prefixed."""
        app.arguments = MagicMock()
        app.arguments.branch = "php-1.43.0-wmf.5"

        branches = app._get_branches()
        assert branches == ["php-1.43.0-wmf.5"]

    def test_get_branches_from_wikiversions(self, app):
        """Test getting branches from wikiversions.json when no branch arg provided (defaults to all)."""
        app.arguments = MagicMock()
        app.arguments.branch = None

        branches = app._get_branches()
        assert set(branches) == {"php-1.43.0-wmf.5", "php-1.43.0-wmf.6"}

    @patch("subprocess.run")
    def test_apply_patches_for_version(self, mock_run, app):
        """Test applying patches for a version."""
        mock_run.return_value = MagicMock(returncode=0)

        app._apply_patches_for_version("1.43.0-wmf.5")

        # Check that subprocess was called with correct command
        assert mock_run.called
        args = mock_run.call_args[0][0]
        assert "/usr/bin/scap" in args
        assert "apply-patches" in args
        assert "--train" in args
        assert "1.43.0-wmf.5" in args

    @patch("subprocess.run")
    def test_apply_patches_for_version_with_defines(self, mock_run, app):
        """Test applying patches with -D defines."""
        mock_run.return_value = MagicMock(returncode=0)
        app.cli_defines = {"test_key": "test_value"}

        app._apply_patches_for_version("1.43.0-wmf.5")

        args = mock_run.call_args[0][0]
        assert "-D" in args
        assert "test_key:test_value" in args

    @patch("subprocess.run")
    def test_run_sync(self, mock_run, app):
        """Test running sync command."""
        mock_run.return_value = MagicMock(returncode=0)

        app._run_sync()

        # Check that subprocess was called
        assert mock_run.called
        args = mock_run.call_args[0][0]
        assert "/usr/bin/scap" in args
        assert "sync-world" in args
        assert "--pause-after-testserver-sync" in args

    @patch("subprocess.run")
    @patch("shutil.copy2")
    @patch("os.chmod")
    @patch("os.makedirs")
    @patch("builtins.input", return_value="")
    def test_main_full_workflow(
        self,
        mock_input,
        mock_makedirs,
        mock_chmod,
        mock_copy,
        mock_run,
        app,
        sample_patch,
    ):
        """Test the full workflow of deploying a patch."""

        # Configure mock subprocess calls
        def subprocess_side_effect(cmd, **kwargs):
            # Mock successful git operations
            result = MagicMock()
            result.returncode = 0
            result.stdout = ""
            return result

        mock_run.side_effect = subprocess_side_effect

        # Set up arguments
        app.arguments = MagicMock()
        app.arguments.patch = sample_patch
        app.arguments.repo = "core"
        app.arguments.branch = "1.43.0-wmf.5"

        # Run main
        exit_code = app.main()

        # Verify success
        assert exit_code == 0

        # Verify patch was copied
        assert mock_copy.called

        # Verify input was called for the sync pause
        assert mock_input.called

        # Verify announcement was made
        assert app.announce.called
        assert "T12345" in str(app.announce.call_args)

    def test_main_no_ticket_in_patch(self, app, tmp_path):
        """Test that main exits if no ticket is found in patch."""
        # Create patch without ticket
        patch_file = tmp_path / "no_ticket.patch"
        patch_file.write_text(create_sample_patch(with_ticket=False))

        app.arguments = MagicMock()
        app.arguments.patch = str(patch_file)

        with pytest.raises(SystemExit) as excinfo:
            app.main()

        assert "No ticket" in str(excinfo.value)

    def test_main_patch_not_found(self, app):
        """Test that main exits if patch file doesn't exist."""
        app.arguments = MagicMock()
        app.arguments.patch = "/nonexistent/patch.patch"

        with pytest.raises(SystemExit) as excinfo:
            app.main()

        assert "not found" in str(excinfo.value)


class TestIntegration:
    """Integration tests that use real git operations."""

    def test_full_patch_workflow(self, tmp_path):
        """Test complete patch deployment workflow with real git."""
        # Set up directory structure
        patches_base = tmp_path / "patches"
        patches_base.mkdir()
        init_git_repo(patches_base)

        version_dir = patches_base / "1.43.0-wmf.5" / "core"
        version_dir.mkdir(parents=True)

        # Create a patch file
        patch_file = tmp_path / "test.patch"
        patch_file.write_text(create_sample_patch(with_ticket=True))

        # Copy patch
        patch_num = security_deploy.get_next_patch_number(str(version_dir))
        new_patch = version_dir / f"{patch_num}-T12345.patch"
        shutil.copy2(patch_file, new_patch)
        os.chmod(new_patch, 0o644)

        # Git add and commit
        subprocess.run(
            ["git", "add", str(new_patch.relative_to(patches_base))],
            cwd=patches_base,
            check=True,
            capture_output=True,
        )
        subprocess.run(
            ["git", "commit", "-m", "Add patch for T12345"],
            cwd=patches_base,
            check=True,
            capture_output=True,
        )

        # Verify patch exists and is committed
        assert new_patch.exists()
        result = subprocess.run(
            ["git", "log", "--oneline"],
            cwd=patches_base,
            capture_output=True,
            text=True,
        )
        assert "T12345" in result.stdout
