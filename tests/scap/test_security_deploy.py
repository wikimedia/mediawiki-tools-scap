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
    """Create a sample patch file content."""
    ticket = "Bug: T12345\n" if with_ticket else ""
    files = files or ["includes/Example.php"]

    diffs = []
    for f in files:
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
    def test_get_tickets_from_patch(self, tmp_path):
        """Test that ticket numbers are extracted from patch commit message."""
        patch_file = tmp_path / "test.patch"
        patch_file.write_text(create_sample_patch(with_ticket=True))
        tickets = security_deploy.get_tickets_from_patch(str(patch_file))
        assert tickets == ["T12345"]

    def test_get_tickets_from_patch_no_ticket(self, tmp_path):
        """Test that empty list is returned when no ticket is found."""
        patch_file = tmp_path / "test.patch"
        patch_file.write_text(create_sample_patch(with_ticket=False))
        tickets = security_deploy.get_tickets_from_patch(str(patch_file))
        assert tickets == []

    def test_get_next_patch_number_empty_dir(self, tmp_path):
        """Test patch numbering in empty directory."""
        assert security_deploy.get_next_patch_number(str(tmp_path)) == "01"

    def test_get_next_patch_number_nonexistent_dir(self, tmp_path):
        """Test patch numbering for nonexistent directory."""
        assert (
            security_deploy.get_next_patch_number(str(tmp_path / "nonexistent")) == "01"
        )

    def test_get_next_patch_number_existing_patches(self, tmp_path):
        """Test patch numbering increments correctly."""
        (tmp_path / "01-T12345.patch").touch()
        (tmp_path / "02-T12346.patch").touch()
        assert security_deploy.get_next_patch_number(str(tmp_path)) == "03"

    def test_fix_subject_line(self, tmp_path):
        """Test that fix_subject_line properly adds SECURITY: prefix."""
        test_cases = [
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

            security_deploy.fix_subject_line(str(patch_file))

            patch_content = patch_file.read_text()
            assert (
                expected_subject in patch_content
            ), f"Test case {idx} failed: expected '{expected_subject}' in {patch_content}"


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
            "stage_dir": str(stage_dir),
            "umask": 0o022,
            "wmf_realm": "earth",
        }

        app.cli_defines = {}
        app.get_logger = MagicMock()
        app.announce = MagicMock()
        app.scap_check_call = MagicMock()

        return app

    @pytest.fixture
    def sample_patch(self, tmp_path):
        """Create a sample patch file."""
        patch_file = tmp_path / "input" / "test.patch"
        patch_file.parent.mkdir()
        patch_file.write_text(create_sample_patch(with_ticket=True))
        return str(patch_file)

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
        """Test getting versions from command argument returns plain version string."""
        app.arguments = MagicMock()
        app.arguments.branch = "1.43.0-wmf.5"

        branches = app._get_branches()
        assert branches == ["1.43.0-wmf.5"]

    def test_get_branches_from_wikiversions(self, app):
        """Test getting versions from wikiversions.json returns plain version strings."""
        app.arguments = MagicMock()
        app.arguments.branch = None

        branches = app._get_branches()
        assert set(branches) == {"1.43.0-wmf.5", "1.43.0-wmf.6"}

    def test_apply_patches_for_version(self, app):
        """Test applying patches for a version calls scap_check_call correctly."""
        app._apply_patches_for_version("1.43.0-wmf.5")

        app.scap_check_call.assert_called_once()
        cmd = app.scap_check_call.call_args[0][0]
        assert "apply-patches" in cmd
        assert "--train" in cmd
        assert "1.43.0-wmf.5" in cmd

    def test_apply_patches_for_version_with_defines(self, app):
        """Test applying patches with -D defines."""
        app.cli_defines = {"test_key": "test_value"}

        app._apply_patches_for_version("1.43.0-wmf.5")

        cmd = app.scap_check_call.call_args[0][0]
        assert "-D" in cmd
        assert "test_key:test_value" in cmd

    def test_run_sync(self, app):
        """Test running sync command calls scap_check_call correctly."""
        app._run_sync()

        app.scap_check_call.assert_called_once()
        cmd = app.scap_check_call.call_args[0][0]
        assert "sync-world" in cmd
        assert "--pause-after-testserver-sync" in cmd

    @patch("scap.security_deploy.gitcmd")
    @patch("scap.security_deploy.check_git_config")
    @patch("builtins.input", return_value="")
    def test_main_full_workflow(
        self, mock_input, mock_check_git, mock_gitcmd, app, sample_patch, tmp_path
    ):
        """Test the full workflow of deploying a patch."""
        app.arguments = MagicMock()
        app.arguments.patch = sample_patch
        app.arguments.repo = "core"
        app.arguments.branch = "1.43.0-wmf.5"
        app.arguments.patch_path = str(tmp_path / "patches")

        exit_code = app.main()

        assert exit_code == 0
        assert mock_input.called
        assert app.announce.called
        assert "T12345" in str(app.announce.call_args)

    def test_main_no_ticket_in_patch(self, app, tmp_path):
        """Test that main exits if no ticket is found in patch."""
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

    @patch("scap.security_deploy.gitcmd")
    @patch("scap.security_deploy.check_git_config")
    @patch("builtins.input", return_value="")
    def test_main_creates_php_prefixed_directory(
        self, mock_input, mock_check_git, mock_gitcmd, app, sample_patch, tmp_path
    ):
        """Test that main creates php-<version> directory structure."""
        app.arguments = MagicMock()
        app.arguments.patch = sample_patch
        app.arguments.repo = "core"
        app.arguments.branch = "1.43.0-wmf.5"
        app.arguments.patch_path = str(tmp_path / "patches")

        app.main()

        expected_dir = os.path.join(
            app.arguments.patch_path, "php-1.43.0-wmf.5", "core"
        )
        assert os.path.exists(expected_dir)

    def test_main_aborts_on_dirty_git(self, app, sample_patch, tmp_path):
        """Test that main aborts if patches directory has uncommitted changes."""
        app.arguments = MagicMock()
        app.arguments.patch = sample_patch
        app.arguments.repo = "core"
        app.arguments.branch = "1.43.0-wmf.5"
        app.arguments.patch_path = str(tmp_path / "patches")

        patches_dir = os.path.join(app.arguments.patch_path, "php-1.43.0-wmf.5", "core")
        os.makedirs(patches_dir)
        open(os.path.join(patches_dir, "dirty.patch"), "w").close()

        with patch("scap.security_deploy.git_is_clean", return_value=False):
            with pytest.raises(SystemExit) as excinfo:
                app.main()

        assert "uncommitted changes" in str(excinfo.value)


class TestIntegration:
    """Integration tests that use real git operations."""

    def test_full_patch_workflow(self, tmp_path):
        """Test complete patch deployment workflow with real git."""
        patches_base = tmp_path / "patches"
        patches_base.mkdir()
        init_git_repo(patches_base)

        # Directory uses php- prefix as the code now creates
        version_dir = patches_base / "php-1.43.0-wmf.5" / "core"
        version_dir.mkdir(parents=True)

        patch_file = tmp_path / "test.patch"
        patch_file.write_text(create_sample_patch(with_ticket=True))

        patch_num = security_deploy.get_next_patch_number(str(version_dir))
        new_patch = version_dir / f"{patch_num}-T12345.patch"
        shutil.copy2(patch_file, new_patch)
        os.chmod(new_patch, 0o644)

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

        assert new_patch.exists()
        result = subprocess.run(
            ["git", "log", "--oneline"],
            cwd=patches_base,
            capture_output=True,
            text=True,
        )
        assert "T12345" in result.stdout
