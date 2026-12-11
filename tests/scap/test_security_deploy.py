# -*- coding: utf-8 -*-
"""Tests for the deploy-security-patch command in scap.patches."""

import os
import subprocess
import textwrap
import pytest
from unittest.mock import patch, MagicMock

from scap import lock as lock_module
from scap import main as main_module
from scap import patches as patches_module

VERSION = "1.43.0-wmf.5"
OTHER_VERSION = "1.43.0-wmf.6"


def run_git(repo_path, *args) -> str:
    return subprocess.run(
        ["git", *args], cwd=repo_path, check=True, capture_output=True, text=True
    ).stdout


def init_git_repo(repo_path):
    """Initialize a git repository with standard test configuration."""
    run_git(repo_path, "init")
    run_git(repo_path, "config", "user.email", "test@example.com")
    run_git(repo_path, "config", "user.name", "Test User")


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
        tickets = patches_module.get_tickets_from_content(
            create_sample_patch(with_ticket=True)
        )
        assert tickets == ["T12345"]

    def test_get_tickets_from_content_no_ticket(self):
        """Test that empty list is returned when no ticket is found."""
        tickets = patches_module.get_tickets_from_content(
            create_sample_patch(with_ticket=False)
        )
        assert tickets == []

    def test_get_tickets_from_content_ignores_body_references(self):
        """Test that only "Bug:" trailers count as tickets."""
        content = create_sample_patch(with_ticket=True).replace(
            "Bug: T12345", "This is a follow up to T99999.\n\nBug: T12345"
        )
        tickets = patches_module.get_tickets_from_content(content)
        assert tickets == ["T12345"]

    def test_get_tickets_from_content_ignores_ticket_in_diff(self):
        """Test that a "Bug:" line after the first diff is not a ticket."""
        content = create_sample_patch(with_ticket=False) + "\nBug: T99999\n"
        tickets = patches_module.get_tickets_from_content(content)
        assert tickets == []

    def test_get_next_patch_number_empty_dir(self, tmp_path):
        """Test patch numbering in empty directory."""
        assert patches_module.get_next_patch_number(str(tmp_path)) == "01"

    def test_get_next_patch_number_nonexistent_dir(self, tmp_path):
        """Test patch numbering for nonexistent directory."""
        assert (
            patches_module.get_next_patch_number(str(tmp_path / "nonexistent")) == "01"
        )

    def test_get_next_patch_number_existing_patches(self, tmp_path):
        """Test patch numbering increments correctly."""
        (tmp_path / "01-T12345.patch").touch()
        (tmp_path / "02-T12346.patch").touch()
        assert patches_module.get_next_patch_number(str(tmp_path)) == "03"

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
            (
                "Subject: [PATCH] Escape output in MediaWiki\\Html\\Html",
                "Subject: [PATCH] SECURITY: Escape output in MediaWiki\\Html\\Html",
            ),
        ]

        for idx, (input_subject, expected_subject) in enumerate(test_cases):
            patch_file = tmp_path / f"test{idx}.patch"
            patch_file.write_text(
                create_sample_patch(with_ticket=True, subject=input_subject)
            )

            patches_module.fix_subject_line(str(patch_file))

            patch_content = patch_file.read_text()
            assert (
                expected_subject in patch_content
            ), f"Test case {idx} failed: expected '{expected_subject}' in {patch_content}"


class TestDeploySecurityPatchCommand:
    """Test the DeploySecurityPatch command class."""

    @pytest.fixture
    def dirs(self, tmp_path):
        """Create a patches repository and a staged core checkout."""
        patches_dir = tmp_path / "patches"
        patches_dir.mkdir()
        init_git_repo(patches_dir)
        (patches_dir / "README").write_text("patches\n")
        run_git(patches_dir, "add", "README")
        run_git(patches_dir, "commit", "-m", "Initial commit")

        stage_dir = tmp_path / "stage"
        core_dir = stage_dir / f"php-{VERSION}"
        (core_dir / "includes").mkdir(parents=True)
        init_git_repo(core_dir)
        (core_dir / "includes" / "Example.php").write_text("<?php\necho 'hello';\n")
        run_git(core_dir, "add", ".")
        run_git(core_dir, "commit", "-m", "Initial commit")

        return {"patches": patches_dir, "stage": stage_dir, "core": core_dir}

    @pytest.fixture
    def sample_patch(self, dirs, tmp_path):
        """Make a real patch for the staged core checkout with git format-patch."""
        core_dir = dirs["core"]
        (core_dir / "includes" / "Example.php").write_text(
            "<?php\necho htmlspecialchars( 'hello' );\n"
        )
        run_git(core_dir, "commit", "-a", "-m", "Fix issue\n\nBug: T12345")
        patch_content = run_git(core_dir, "format-patch", "-1", "--stdout")
        run_git(core_dir, "reset", "--hard", "HEAD~1")

        patch_file = tmp_path / "input" / "test.patch"
        patch_file.parent.mkdir()
        patch_file.write_text(patch_content)
        return str(patch_file)

    @pytest.fixture
    def app(self, dirs):
        """Create a DeploySecurityPatch app instance with test configuration."""
        app = patches_module.DeploySecurityPatch("scap")
        app.config = {
            "patch_path": str(dirs["patches"]),
            "stage_dir": str(dirs["stage"]),
            "umask": 0o022,
        }

        app.cli_defines = {}
        app.get_logger = MagicMock()
        app.announce = MagicMock()
        app.lock = MagicMock()
        app.lock_mediawiki_staging = MagicMock()
        app.prompt_for_approval_or_exit = MagicMock()
        app.active_wikiversions = MagicMock(return_value=[VERSION])
        app.output_line = MagicMock()
        app.scap_check_call = MagicMock()

        app.arguments = MagicMock()
        app.arguments.repo = "core"
        app.arguments.version = VERSION
        return app

    def staged_patch_path(self, app, name="01-T12345.patch"):
        return os.path.join(app.config["patch_path"], VERSION, "core", name)

    def sync_calls(self, app):
        return [
            c for c in app.scap_check_call.call_args_list if "sync-world" in c[0][0]
        ]

    def test_get_repository_from_arg(self, app):
        """Test getting repository from command argument."""
        app.arguments.repo = "extensions/VisualEditor"
        assert app._get_repository() == "extensions/VisualEditor"

    @pytest.mark.parametrize(
        "repo", ["Vector", "extensions/", "extensions/Foo/bar", "core/includes"]
    )
    def test_get_repository_rejects_bad_repo(self, app, repo):
        """Test that a repository that apply-patches does not read is refused."""
        app.arguments.repo = repo
        with pytest.raises(SystemExit) as excinfo:
            app._get_repository()
        assert "is not valid" in str(excinfo.value)

    def test_get_repository_prompt_core(self, app):
        """Test the interactive prompt for core."""
        app.arguments.repo = None
        app.prompt_choices = MagicMock(return_value="c")
        assert app._get_repository() == "core"

    def test_get_repository_prompt_extension(self, app):
        """Test the interactive prompt for an extension."""
        app.arguments.repo = None
        app.prompt_choices = MagicMock(return_value="e")
        app.input_line = MagicMock(return_value="VisualEditor")
        assert app._get_repository() == "extensions/VisualEditor"

    def test_get_repository_prompt_skin(self, app):
        """Test the interactive prompt for a skin."""
        app.arguments.repo = None
        app.prompt_choices = MagicMock(return_value="s")
        app.input_line = MagicMock(return_value="Vector")
        assert app._get_repository() == "skins/Vector"

    def test_get_repository_prompt_empty_name_aborts(self, app):
        """Test that an empty extension name stops the command."""
        app.arguments.repo = None
        app.prompt_choices = MagicMock(return_value="e")
        app.input_line = MagicMock(return_value="")
        with pytest.raises(SystemExit) as excinfo:
            app._get_repository()
        assert "No extension name" in str(excinfo.value)

    def test_get_versions_from_arg(self, app):
        """Test getting versions from command argument."""
        assert app._get_versions() == [VERSION]

    def test_get_versions_from_active_versions(self, app):
        """Test getting versions from the active staged versions."""
        app.arguments.version = None
        assert app._get_versions() == [VERSION]
        app.active_wikiversions.assert_called_once_with("stage")

    def test_get_staging_repo_dir(self, app, dirs):
        assert app._get_staging_repo_dir(VERSION, "core") == str(dirs["core"])
        assert app._get_staging_repo_dir(VERSION, "skins/Vector") == os.path.join(
            str(dirs["core"]), "skins/Vector"
        )

    @patch("scap.patches.lint.check_valid_syntax")
    def test_main_full_workflow(self, mock_lint, app, dirs, sample_patch):
        """Test the full workflow of deploying a patch."""
        app.arguments.patch = sample_patch
        core_head_before = run_git(dirs["core"], "rev-parse", "HEAD")

        assert app.main() == 0

        # The patch is applied to the staged code
        assert run_git(dirs["core"], "rev-parse", "HEAD") != core_head_before
        assert "htmlspecialchars" in (dirs["core"] / "includes/Example.php").read_text()

        # The patch is committed to the patches repository
        assert os.path.exists(self.staged_patch_path(app))
        assert patches_module.git_is_clean(str(dirs["patches"]))
        log = run_git(dirs["patches"], "log", "--oneline", "-1")
        assert f"Add patch for T12345 on version {VERSION}" in log

        # The changed PHP file is linted
        linted_files = mock_lint.call_args[0][1]
        assert [os.path.normpath(f) for f in linted_files] == [
            str(dirs["core"] / "includes" / "Example.php")
        ]

        # sync-world gets the log message. The command itself does not announce.
        app.prompt_for_approval_or_exit.assert_called_once()
        app.lock.assert_called_once()
        assert app.lock.call_args[0][0] == lock_module.BACKPORT_LOCK_FILE
        app.lock_mediawiki_staging.assert_called_once()
        sync_calls = self.sync_calls(app)
        assert len(sync_calls) == 1
        sync_cmd = sync_calls[0][0][0]
        assert "--pause-after-testserver-sync" in sync_cmd
        assert sync_cmd[-1] == "Security patch T12345 deployed for T12345"
        assert not app.announce.called

    @patch("scap.patches.lint.check_valid_syntax")
    def test_main_same_patch_twice_aborts(self, mock_lint, app, dirs, sample_patch):
        """Test that a patch that is already applied does not get deployed again."""
        app.arguments.patch = sample_patch
        app.main()
        patches_head = run_git(dirs["patches"], "rev-parse", "HEAD")
        app.scap_check_call.reset_mock()

        with pytest.raises(SystemExit) as excinfo:
            app.main()

        assert "already applied" in str(excinfo.value)
        assert not os.path.exists(self.staged_patch_path(app, "02-T12345.patch"))
        assert run_git(dirs["patches"], "rev-parse", "HEAD") == patches_head
        assert patches_module.git_is_clean(str(dirs["patches"]))
        assert not self.sync_calls(app)

    def test_main_apply_failure_removes_copy(self, app, dirs, tmp_path):
        """Test that a patch that does not apply is removed and not committed."""
        bad_patch = tmp_path / "bad.patch"
        bad_patch.write_text(create_sample_patch(files=["includes/Example.php"]))
        app.arguments.patch = str(bad_patch)
        patches_head = run_git(dirs["patches"], "rev-parse", "HEAD")

        with pytest.raises(SystemExit) as excinfo:
            app.main()

        assert "Failed to apply the patch" in str(excinfo.value)
        assert not os.path.exists(self.staged_patch_path(app))
        assert run_git(dirs["patches"], "rev-parse", "HEAD") == patches_head
        assert patches_module.git_is_clean(str(dirs["patches"]))
        assert patches_module.git_is_clean(str(dirs["core"]))
        assert not self.sync_calls(app)

    def test_main_lint_failure_resets_staging(self, app, dirs, sample_patch):
        """Test that a lint failure puts back the staged code and removes the copy."""
        app.arguments.patch = sample_patch
        core_head_before = run_git(dirs["core"], "rev-parse", "HEAD")

        with patch(
            "scap.patches.lint.check_valid_syntax",
            side_effect=SystemExit("php lint failed"),
        ):
            with pytest.raises(SystemExit) as excinfo:
                app.main()

        assert "php lint failed" in str(excinfo.value)
        assert run_git(dirs["core"], "rev-parse", "HEAD") == core_head_before
        assert not os.path.exists(self.staged_patch_path(app))
        assert patches_module.git_is_clean(str(dirs["patches"]))
        assert not self.sync_calls(app)

    def test_main_missing_staging_dir_aborts(self, app, sample_patch):
        """Test that a repository that is not in the staged code stops the command."""
        app.arguments.patch = sample_patch
        app.arguments.repo = "extensions/DoesNotExist"

        with pytest.raises(SystemExit) as excinfo:
            app.main()

        assert "Directory not found" in str(excinfo.value)
        assert not app.scap_check_call.called
        assert not os.path.exists(
            os.path.join(app.config["patch_path"], VERSION, "extensions")
        )

    def test_main_no_ticket_in_patch(self, app, tmp_path):
        """Test that main exits if no "Bug:" trailer is found in patch."""
        patch_file = tmp_path / "no_ticket.patch"
        patch_file.write_text(create_sample_patch(with_ticket=False))
        app.arguments.patch = str(patch_file)

        with pytest.raises(SystemExit) as excinfo:
            app.main()

        assert 'No "Bug: T#####" line found' in str(excinfo.value)

    def test_main_patch_not_found(self, app):
        """Test that main exits if patch file doesn't exist."""
        app.arguments.patch = "/nonexistent/patch.patch"

        with pytest.raises(SystemExit) as excinfo:
            app.main()

        assert "not found" in str(excinfo.value)

    def test_main_aborts_on_dirty_patches_repo(self, app, dirs, sample_patch):
        """Test that main aborts if the patches repository has uncommitted changes."""
        app.arguments.patch = sample_patch
        (dirs["patches"] / "dirty.patch").write_text("dirty\n")

        with pytest.raises(SystemExit) as excinfo:
            app.main()

        assert "git is not clean" in str(excinfo.value)
        assert not app.scap_check_call.called

    @patch("scap.patches.lint.check_valid_syntax")
    def test_main_sync_declined(self, mock_lint, app, sample_patch):
        """Test that sync-world does not run if the user does not approve."""
        app.arguments.patch = sample_patch
        app.prompt_for_approval_or_exit.side_effect = SystemExit(0)

        with pytest.raises(SystemExit):
            app.main()

        assert not self.sync_calls(app)

    @patch("scap.patches.lint.check_valid_syntax")
    def test_main_commit_failure_resets_staging(
        self, mock_lint, app, dirs, sample_patch
    ):
        """Test that a commit failure puts back the staged code and removes the copy."""
        app.arguments.patch = sample_patch
        core_head_before = run_git(dirs["core"], "rev-parse", "HEAD")
        patches_head = run_git(dirs["patches"], "rev-parse", "HEAD")

        # Make "git commit" fail in the patches repository
        hook = dirs["patches"] / ".git" / "hooks" / "pre-commit"
        hook.write_text("#!/bin/sh\nexit 1\n")
        hook.chmod(0o755)

        with pytest.raises(SystemExit) as excinfo:
            app.main()

        assert "Failed to commit patch" in str(excinfo.value)
        assert run_git(dirs["core"], "rev-parse", "HEAD") == core_head_before
        assert patches_module.git_is_clean(str(dirs["core"]))
        assert not os.path.exists(self.staged_patch_path(app))
        assert run_git(dirs["patches"], "rev-parse", "HEAD") == patches_head
        assert patches_module.git_is_clean(str(dirs["patches"]))
        assert not self.sync_calls(app)

    @pytest.fixture
    def other_checkout(self, dirs):
        """Create a staged core checkout for a second version.

        The sample patch does not apply to it, because its file is different.
        """
        other_core_dir = dirs["stage"] / f"php-{OTHER_VERSION}"
        (other_core_dir / "includes").mkdir(parents=True)
        init_git_repo(other_core_dir)
        (other_core_dir / "includes" / "Example.php").write_text(
            "<?php\nprint 'different';\n"
        )
        run_git(other_core_dir, "add", ".")
        run_git(other_core_dir, "commit", "-m", "Initial commit")
        return other_core_dir

    @patch("scap.patches.lint.check_valid_syntax")
    def test_main_failure_undoes_earlier_versions(
        self, mock_lint, app, dirs, sample_patch, other_checkout
    ):
        """Test that a failure for one version also undoes the versions before it."""
        app.arguments.patch = sample_patch
        app.arguments.version = None
        app.active_wikiversions = MagicMock(return_value=[VERSION, OTHER_VERSION])
        core_head_before = run_git(dirs["core"], "rev-parse", "HEAD")
        patches_head_before = run_git(dirs["patches"], "rev-parse", "HEAD")

        with pytest.raises(SystemExit) as excinfo:
            app.main()

        assert "Failed to apply the patch" in str(excinfo.value)
        # The first version was applied and committed, then undone
        assert run_git(dirs["core"], "rev-parse", "HEAD") == core_head_before
        assert run_git(dirs["patches"], "rev-parse", "HEAD") == patches_head_before
        assert not os.path.exists(self.staged_patch_path(app))
        assert patches_module.git_is_clean(str(dirs["patches"]))
        assert patches_module.git_is_clean(str(other_checkout))
        assert not self.sync_calls(app)

    def rolled_back_sync(self, cmd):
        if "sync-world" in cmd:
            raise subprocess.CalledProcessError(main_module.ROLLED_BACK_STATUS, cmd)

    @patch("scap.patches.lint.check_valid_syntax")
    def test_main_rolled_back_sync_undoes_patch(
        self, mock_lint, app, dirs, sample_patch
    ):
        """Test that a rolled back sync removes the patch from staging and /srv/patches."""
        app.arguments.patch = sample_patch
        app.scap_check_call.side_effect = self.rolled_back_sync
        core_head_before = run_git(dirs["core"], "rev-parse", "HEAD")
        patches_head_before = run_git(dirs["patches"], "rev-parse", "HEAD")

        with pytest.raises(SystemExit) as excinfo:
            app.main()

        assert "The deployment was rolled back" in str(excinfo.value)
        assert run_git(dirs["core"], "rev-parse", "HEAD") == core_head_before
        assert run_git(dirs["patches"], "rev-parse", "HEAD") == patches_head_before
        assert not os.path.exists(self.staged_patch_path(app))
        assert app.lock_mediawiki_staging.call_count == 2

    @patch("scap.patches.lint.check_valid_syntax")
    def test_main_rolled_back_sync_keeps_later_patches_commits(
        self, mock_lint, app, dirs, sample_patch
    ):
        """Test that a rollback does not reset /srv/patches if it changed later."""
        app.arguments.patch = sample_patch
        core_head_before = run_git(dirs["core"], "rev-parse", "HEAD")

        def commit_then_roll_back(cmd):
            if "sync-world" in cmd:
                (dirs["patches"] / "OTHER").write_text("other change\n")
                run_git(dirs["patches"], "add", "OTHER")
                run_git(dirs["patches"], "commit", "-m", "Other change")
                self.rolled_back_sync(cmd)

        app.scap_check_call.side_effect = commit_then_roll_back

        with pytest.raises(SystemExit):
            app.main()

        assert run_git(dirs["core"], "rev-parse", "HEAD") == core_head_before
        assert os.path.exists(self.staged_patch_path(app))
        assert "Other change" in run_git(dirs["patches"], "log", "--oneline", "-1")

    @patch("scap.patches.lint.check_valid_syntax")
    def test_main_failed_sync_keeps_patch(self, mock_lint, app, dirs, sample_patch):
        """Test that a sync failure without a rollback does not undo the patch."""
        app.arguments.patch = sample_patch
        app.scap_check_call.side_effect = subprocess.CalledProcessError(
            1, ["sync-world"]
        )
        core_head_before = run_git(dirs["core"], "rev-parse", "HEAD")

        with pytest.raises(subprocess.CalledProcessError):
            app.main()

        assert run_git(dirs["core"], "rev-parse", "HEAD") != core_head_before
        assert os.path.exists(self.staged_patch_path(app))
        app.lock_mediawiki_staging.assert_called_once()
