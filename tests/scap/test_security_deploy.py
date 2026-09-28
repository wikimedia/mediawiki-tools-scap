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
from scap.runcmd import FailedCommand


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
    def test_get_tickets_from_content(self):
        """Test that ticket numbers are extracted from patch commit message."""
        tickets = security_deploy.get_tickets_from_content(
            create_sample_patch(with_ticket=True)
        )
        assert tickets == ["T12345"]

    def test_get_tickets_from_content_no_ticket(self):
        """Test that empty list is returned when no ticket is found."""
        tickets = security_deploy.get_tickets_from_content(
            create_sample_patch(with_ticket=False)
        )
        assert tickets == []

    def test_get_tickets_from_content_ignores_body_references(self):
        """Test that only "Bug:" trailers count as tickets."""
        content = create_sample_patch(with_ticket=True).replace(
            "Bug: T12345", "This is a follow up to T99999.\n\nBug: T12345"
        )
        tickets = security_deploy.get_tickets_from_content(content)
        assert tickets == ["T12345"]

    def test_get_tickets_from_content_ignores_ticket_in_diff(self):
        """Test that a "Bug:" line after the first diff is not a ticket."""
        content = create_sample_patch(with_ticket=False) + "\nBug: T99999\n"
        tickets = security_deploy.get_tickets_from_content(content)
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
            "patch_path": str(patches_dir),
            "stage_dir": str(stage_dir),
            "umask": 0o022,
            "wmf_realm": "earth",
        }

        app.cli_defines = {}
        app.get_logger = MagicMock()
        app.announce = MagicMock()
        app.scap_check_call = MagicMock()
        app.input_line = MagicMock(return_value="")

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

    def test_get_repository_arg_is_not_rewritten(self, app):
        """Test that the --repo value goes through unchanged."""
        app.arguments = MagicMock()
        app.arguments.repo = "extensions/VisualEditor"

        repo = app._get_repository()
        assert repo == "extensions/VisualEditor"

    def test_get_repository_prompt_core(self, app):
        """Test the interactive prompt for core."""
        app.arguments = MagicMock()
        app.arguments.repo = None
        app.prompt_choices = MagicMock(return_value="c")

        assert app._get_repository() == "core"

    def test_get_repository_prompt_extension(self, app):
        """Test the interactive prompt for an extension."""
        app.arguments = MagicMock()
        app.arguments.repo = None
        app.prompt_choices = MagicMock(return_value="e")
        app.input_line = MagicMock(return_value="VisualEditor")

        assert app._get_repository() == "extensions/VisualEditor"

    def test_get_repository_prompt_skin(self, app):
        """Test the interactive prompt for a skin."""
        app.arguments = MagicMock()
        app.arguments.repo = None
        app.prompt_choices = MagicMock(return_value="s")
        app.input_line = MagicMock(return_value="Vector")

        assert app._get_repository() == "skins/Vector"

    def test_get_repository_prompt_empty_name_aborts(self, app):
        """Test that an empty extension name stops the command."""
        app.arguments = MagicMock()
        app.arguments.repo = None
        app.prompt_choices = MagicMock(return_value="e")
        app.input_line = MagicMock(return_value="")

        with pytest.raises(SystemExit) as excinfo:
            app._get_repository()

        assert "No extension name" in str(excinfo.value)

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

        app.scap_check_call.assert_called_once_with(
            ["apply-patches", "--train", "1.43.0-wmf.5", "--abort-git-am-on-fail"]
        )

    def test_run_sync(self, app):
        """Test running sync command calls scap_check_call correctly."""
        app._run_sync()

        app.scap_check_call.assert_called_once()
        cmd = app.scap_check_call.call_args[0][0]
        assert "sync-world" in cmd
        assert "--pause-after-testserver-sync" in cmd

    @patch("scap.security_deploy.gitcmd")
    @patch("scap.security_deploy.check_git_config")
    def test_main_full_workflow(
        self, mock_check_git, mock_gitcmd, app, sample_patch, tmp_path
    ):
        """Test the full workflow of deploying a patch."""
        app.arguments = MagicMock()
        app.arguments.patch = sample_patch
        app.arguments.repo = "core"
        app.arguments.branch = "1.43.0-wmf.5"

        exit_code = app.main()

        assert exit_code == 0
        assert app.input_line.called
        assert app.announce.called
        assert "T12345" in str(app.announce.call_args)

    def test_main_no_ticket_in_patch(self, app, tmp_path):
        """Test that main exits if no "Bug:" trailer is found in patch."""
        patch_file = tmp_path / "no_ticket.patch"
        patch_file.write_text(create_sample_patch(with_ticket=False))

        app.arguments = MagicMock()
        app.arguments.patch = str(patch_file)

        with pytest.raises(SystemExit) as excinfo:
            app.main()

        assert 'No "Bug: T#####" line found' in str(excinfo.value)

    def test_main_patch_not_found(self, app):
        """Test that main exits if patch file doesn't exist."""
        app.arguments = MagicMock()
        app.arguments.patch = "/nonexistent/patch.patch"

        with pytest.raises(SystemExit) as excinfo:
            app.main()

        assert "not found" in str(excinfo.value)

    @patch("scap.security_deploy.gitcmd")
    @patch("scap.security_deploy.check_git_config")
    def test_main_creates_version_directory(
        self, mock_check_git, mock_gitcmd, app, sample_patch
    ):
        """Test that main creates the <version>/<repo> directory structure."""
        app.arguments = MagicMock()
        app.arguments.patch = sample_patch
        app.arguments.repo = "core"
        app.arguments.branch = "1.43.0-wmf.5"

        app.main()

        expected_patch = os.path.join(
            app.config["patch_path"], "1.43.0-wmf.5", "core", "01-T12345.patch"
        )
        assert os.path.exists(expected_patch)

    def test_main_aborts_on_dirty_git(self, app, sample_patch):
        """Test that main aborts if patches directory has uncommitted changes."""
        app.arguments = MagicMock()
        app.arguments.patch = sample_patch
        app.arguments.repo = "core"
        app.arguments.branch = "1.43.0-wmf.5"

        patches_dir = os.path.join(app.config["patch_path"], "1.43.0-wmf.5", "core")
        os.makedirs(patches_dir)
        open(os.path.join(patches_dir, "dirty.patch"), "w").close()

        with patch("scap.security_deploy.git_is_clean", return_value=False):
            with pytest.raises(SystemExit) as excinfo:
                app.main()

        assert "uncommitted changes" in str(excinfo.value)

    @patch("scap.security_deploy.gitcmd")
    @patch("scap.security_deploy.check_git_config")
    def test_main_stops_when_apply_patches_fails(
        self, mock_check_git, mock_gitcmd, app, sample_patch
    ):
        """Test that a failure of apply-patches stops the command before sync."""
        app.arguments = MagicMock()
        app.arguments.patch = sample_patch
        app.arguments.repo = "core"
        app.arguments.branch = "1.43.0-wmf.5"
        app.scap_check_call.side_effect = subprocess.CalledProcessError(
            1, ["scap", "apply-patches"]
        )

        with pytest.raises(subprocess.CalledProcessError):
            app.main()

        app.scap_check_call.assert_called_once_with(
            ["apply-patches", "--train", "1.43.0-wmf.5", "--abort-git-am-on-fail"]
        )
        assert not app.input_line.called
        assert not app.announce.called

    @patch("scap.security_deploy.gitcmd")
    @patch("scap.security_deploy.check_git_config")
    def test_main_stops_at_first_failing_version(
        self, mock_check_git, mock_gitcmd, app, sample_patch
    ):
        """Test that a failure for one version stops work on the other versions."""
        app.arguments = MagicMock()
        app.arguments.patch = sample_patch
        app.arguments.repo = "core"
        app.arguments.branch = None
        app.scap_check_call.side_effect = subprocess.CalledProcessError(
            1, ["scap", "apply-patches"]
        )

        with pytest.raises(subprocess.CalledProcessError):
            app.main()

        # Only the first of the two active versions is attempted.
        assert app.scap_check_call.call_count == 1

    @patch("scap.security_deploy.check_git_config")
    def test_main_aborts_when_commit_fails(self, mock_check_git, app, sample_patch):
        """Test that main aborts if the patch cannot be committed."""
        app.arguments = MagicMock()
        app.arguments.patch = sample_patch
        app.arguments.repo = "core"
        app.arguments.branch = "1.43.0-wmf.5"

        with patch(
            "scap.security_deploy.gitcmd",
            side_effect=FailedCommand("git", 1, "", "nothing to commit"),
        ):
            with pytest.raises(SystemExit) as excinfo:
                app.main()

        assert "Failed to commit patch" in str(excinfo.value)
        assert not app.scap_check_call.called


class TestIntegration:
    """Integration tests that use real git operations."""

    def test_full_patch_workflow(self, tmp_path):
        """Test complete patch deployment workflow with real git."""
        patches_base = tmp_path / "patches"
        patches_base.mkdir()
        init_git_repo(patches_base)

        version_dir = patches_base / "1.43.0-wmf.5" / "core"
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
