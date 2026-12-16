from unittest import mock

import pytest
from scap import cli, history


@pytest.fixture
def cmd(request):
    """Fully initialized class"""
    # This is quite convoluted.
    # We instantiate a dummy subclass from the factory.
    # By doing this, we return a fully configured
    # application.

    if not hasattr(request, "param"):
        app = cli.Application.factory(["sync-world"])
    else:
        app = cli.Application.factory(request.param)

    # Do some basic initialization
    app.setup()

    return app


def test_init():
    expected_name = "sync"
    app = cli.Application(expected_name)
    assert app.program_name == expected_name


@pytest.mark.parametrize(
    "cmd",
    [
        # Args ok
        ["sync-world", "-n", "-w", "7"],
        # Args ok
        ["sync-world", "-n", "--canary-wait-time", "30"],
        # Args ok
        ["sync-world", "-n", "-w", "92"],
        # Wrong way of specifying canary wait time
        ["sync-world", "-n", "-D", "canary_wait_time:30"],
    ],
    indirect=True,
)
def test_scap_sync_world_flags(cmd):
    # Testing if we are parsing -w propertly. argparse makes sure cw
    # is int or exists if -w flag is set, so no need to test for those.
    try:
        cmd.main(cmd.extra_arguments)
    except ValueError as ve:
        assert "canary_wait_time" in cmd.arguments.defines[0]
        assert "defined" in str(ve)


@pytest.mark.parametrize(
    "cmd,expected",
    [
        (["sync-world"], False),
        (["sync-world", "--scope", "*"], False),
        (["sync-world", "--scope", "pretrain"], True),
        (["sync-world", "--scope", "pretrain,train"], True),
        (["sync-world", "--k8s-only"], True),
        (["sync-file", "somefile"], False),
        (["sync-file", "somefile", "--scope", "pretrain"], True),
    ],
    indirect=["cmd"],
)
def test_scope_implies_k8s_only(cmd, expected):
    # A scoped deploy (--scope other than "*") applies only to Kubernetes
    # targets, so it must force a k8s-only sync.
    assert cmd._k8s_only_sync() is expected


def test_supervise_without_k8s_deployment():
    # When deploy_mw_container_image is False (e.g. a bare-metal-only sync on beta),
    # k8s_ops.k8s_deployments_config is never populated. _supervise must not touch
    # it; it should fall back to a single check over the (empty) k8s targets plus
    # the bare-metal hosts.
    from types import SimpleNamespace
    from scap.main import AbstractSync
    from scap.kubernetes import CANARIES

    class _K8sOpsStub:
        def get_stage_dep_configs(self, stage):
            return []

        def __getattr__(self, name):
            raise AssertionError(
                f"k8s_ops.{name} accessed when deploy_mw_container_image is False"
            )

    captured = {}

    def fake_run_logstash_checks(stage_label, checks, wait_time, comparison):
        captured["checks"] = checks
        captured["wait_time"] = wait_time
        return True

    fake_self = SimpleNamespace(
        config={"deploy_mw_container_image": False},
        k8s_ops=_K8sOpsStub(),
        _logstash_checker=lambda dep_configs, baremetal: (
            "checker",
            dep_configs,
            baremetal,
        ),
        _run_logstash_checks=fake_run_logstash_checks,
        _canary_comparison=lambda: None,
    )

    result = AbstractSync._supervise(
        fake_self, CANARIES, "canary", 10, 60, ["bm-canary"]
    )

    assert result is True
    # One fallback check: empty k8s targets, bare-metal hosts, fallback threshold.
    assert captured["checks"] == [(("checker", [], ["bm-canary"]), 10)]
    assert captured["wait_time"] == 60


def _supervise_stub(commands, commands_ok, calls):
    from types import SimpleNamespace
    from scap.kubernetes import LogstashCheck

    dep_conf = SimpleNamespace(
        supervision_rules=[object()],  # non-None -> supervision path
        resolve_command_checks=lambda stage: commands,
        resolve_logstash_checks=lambda stage: [
            LogstashCheck(threshold=10, scope="train", stage="canaries")
        ],
        supervised_dep_configs=lambda scope, stage: [],
    )

    def fake_run_commands(stage_label, cmds):
        calls.append(("commands", cmds))
        return commands_ok

    def fake_run_logstash(stage_label, checks, wait_time, comparison):
        calls.append(("logstash", checks))
        calls.append(("comparison", comparison))
        return True

    return SimpleNamespace(
        config={"deploy_mw_container_image": True},
        k8s_ops=SimpleNamespace(k8s_deployments_config=dep_conf),
        _run_command_checks=fake_run_commands,
        _logstash_checker=lambda dep_configs, baremetal, label, window: (
            "checker",
            label,
            window,
        ),
        _run_logstash_checks=fake_run_logstash,
        _canary_comparison=lambda: "comparison",
    )


def test_supervise_runs_commands_before_logstash():
    from scap.main import AbstractSync
    from scap.kubernetes import CANARIES

    calls = []
    fake_self = _supervise_stub(["httpbb --hosts=x"], True, calls)

    result = AbstractSync._supervise(fake_self, CANARIES, "canary", 10, 60, [])

    assert result is True
    # Commands run first, then the logstash checks.
    assert [kind for kind, _ in calls] == ["commands", "logstash", "comparison"]
    assert calls[0][1] == ["httpbb --hosts=x"]
    assert calls[1][1] == [(("checker", "train canaries", 20), 10)]
    # The canary stage logs the comparison.
    assert calls[2][1] == "comparison"


def test_only_the_canary_stage_logs_the_comparison():
    from scap.main import AbstractSync
    from scap.kubernetes import PRODUCTION

    calls = []
    fake_self = _supervise_stub([], True, calls)

    AbstractSync._supervise(fake_self, PRODUCTION, "production", 150, 20, [])

    assert ("comparison", None) in calls


def test_canary_comparison_names_the_canary_releases_of_each_namespace():
    from types import SimpleNamespace
    from scap.main import AbstractSync
    from scap.kubernetes import CANARIES, PRODUCTION, TEST_SERVERS

    def dep_config(namespace, release):
        return SimpleNamespace(namespace=namespace, release=release)

    stages = {
        TEST_SERVERS: [dep_config("mw-debug", "pinkunicorn")],
        CANARIES: [dep_config("mw-web", "canary")],
        PRODUCTION: [dep_config("mw-web", "main"), dep_config("mw-web", "next")],
    }
    fake_self = SimpleNamespace(
        config={
            "deploy_mw_container_image": True,
            "thanos_query_url": "https://thanos.example",
            "logstash_url": "http://logstash.example",
            "logstash_credentials_file": None,
        },
        k8s_ops=SimpleNamespace(get_stage_dep_configs=lambda stage: stages[stage]),
        get_logger=lambda: mock.Mock(),
    )

    comparison = AbstractSync._canary_comparison(fake_self)

    assert comparison.canary_releases == {"mw-debug": set(), "mw-web": {"canary"}}


def test_logstash_checks_log_the_comparison_after_the_checks():
    from types import SimpleNamespace
    from scap.main import AbstractSync

    events = []
    checker = SimpleNamespace(
        window_size=20, check=lambda threshold, span: events.append("check") or True
    )
    comparison = SimpleNamespace(
        log=lambda start, end: events.append(("comparison", end - start))
    )
    fake_self = SimpleNamespace(
        config={"logstash_url": "http://logstash.example"},
        get_logger=lambda: mock.Mock(),
        report_status=lambda message, log=False: None,
        retry_ignore_rollback_or_exit=lambda label, test_func: test_func(),
    )

    with (
        mock.patch("time.sleep"),
        mock.patch("time.time", side_effect=[100, 100, 160, 161]),
    ):
        AbstractSync._run_logstash_checks(
            fake_self, "canary", [(checker, 10)], 60, comparison
        )

    assert events == ["check", ("comparison", 61)]


def test_logstash_checks_wait_for_the_longest_window():
    """A wait shorter than a check's window would count errors from before the deployment."""
    from types import SimpleNamespace
    from scap.main import AbstractSync

    statuses = []
    spans = []
    checker = SimpleNamespace(
        window_size=60, check=lambda threshold, span: spans.append(span) or True
    )
    fake_self = SimpleNamespace(
        config={"logstash_url": "http://logstash.example"},
        get_logger=lambda: mock.Mock(),
        report_status=lambda message, log=False: statuses.append(message),
        retry_ignore_rollback_or_exit=lambda label, test_func: test_func(),
    )

    with mock.patch("time.sleep") as sleep:
        assert AbstractSync._run_logstash_checks(
            fake_self, "canary", [(checker, 10)], 20
        )

    assert statuses == ["Waiting 60 seconds for canary traffic..."]
    sleep.assert_called_once_with(60)
    # The check counts the whole wait.
    assert spans == [60]


def test_supervise_failing_commands_skip_logstash():
    from scap.main import AbstractSync
    from scap.kubernetes import CANARIES

    calls = []
    fake_self = _supervise_stub(["httpbb --hosts=x"], False, calls)

    result = AbstractSync._supervise(fake_self, CANARIES, "canary", 10, 60, [])

    assert result is False
    # Commands failed, so the logstash checks are never run.
    assert [kind for kind, _ in calls] == ["commands"]


api_canaries = ["pigeon.w.o", "crow.w.o", "cormorant.w.o", "flamingo.w.o"]
app_canaries = ["birdy.w.o", "hawk.w.o", "duck.w.o", "chick.w.o"]


def test__get_api_canary_list(cmd, mocker):
    tl = mocker.patch("scap.targets.get")
    tl.return_value.all = api_canaries
    assert cmd._get_api_canary_list() == api_canaries


def test__get_app_canary_list(cmd, mocker):
    tl = mocker.patch("scap.targets.get")
    tl.return_value.all = app_canaries
    assert cmd._get_app_canary_list() == app_canaries


def test__get_canary_list(cmd, mocker):
    canary_targets = mocker.patch("scap.targets.get")

    def side_effect_cb(label, config):
        tgt = mocker.MagicMock()
        if label == "dsh_api_canaries":
            all = api_canaries
        else:
            all = app_canaries
        tgt.all = all
        return tgt

    canary_targets.side_effect = side_effect_cb
    assert sorted(cmd._get_canary_list()) == sorted(app_canaries + api_canaries)


def test_exclude_wikiversions():
    sync_world_app = cli.Application.factory(["sync-world"])
    sync_world_app.setup()

    assert "--exclude-wikiversions.php" in sync_world_app._base_scap_pull_command()

    sync_wikiversions_app = cli.Application.factory(["sync-wikiversions"])
    sync_wikiversions_app.setup()

    assert (
        "--exclude-wikiversions.php"
        not in sync_wikiversions_app._base_scap_pull_command()
    )


def test_handle_exception(cmd, mocker):
    cmd.arguments = mocker.MagicMock()
    cmd.arguments.no_log_message = False

    # Mock the logger
    get_log = mocker.patch("logging.getLogger")
    announcer = get_log.return_value

    valueError = ValueError("test")

    assert cmd._handle_exception(valueError) == 1

    get_log.assert_called_with("scap.announce")
    assert cmd._announce_logger == announcer
    announcer.info.assert_called()


def test_init_history_records_the_staged_checkouts(cmd, mocker):
    checkouts = [
        history.Checkout(
            repo="repo",
            branch="branch",
            directory="/srv/mediawiki-staging",
            commit_ref="commit",
        )
    ]
    mocker.patch.object(cmd, "collect_staged_checkouts", return_value=checkouts)
    mocker.patch.object(cmd, "scap_history_dbfile", return_value="/tmp/history.db")

    cmd._init_history()

    assert cmd.deployment_log_entry.checkouts == checkouts


@pytest.mark.parametrize(
    "command,succeeded,expected",
    [
        (
            ["sync-wikiversions", "group1 to 1.42.0-wmf.00"],
            True,
            "rebuilt and synchronized wikiversions files: group1 to 1.42.0-wmf.00",
        ),
        (
            ["sync-wikiversions", "group1 to 1.42.0-wmf.00"],
            False,
            "failed to synchronize wikiversions files: group1 to 1.42.0-wmf.00",
        ),
        (
            ["sync-world", "Backport for Fix foo"],
            True,
            "Finished scap sync-world: Backport for Fix foo (duration: 00m 00s)",
        ),
        (
            ["sync-world", "Backport for Fix foo"],
            False,
            "Failed scap sync-world: Backport for Fix foo (duration: 00m 00s)",
        ),
        (
            ["sync-file", "php", "Update php"],
            True,
            "Synchronized php: Update php (duration: 00m 00s)",
        ),
        (
            ["sync-file", "php", "Update php"],
            False,
            "Failed to synchronize php: Update php (duration: 00m 00s)",
        ),
    ],
)
def test_sync_announces_the_outcome(mocker, command, succeeded, expected):
    app = cli.Application.factory(command)
    app.setup()
    announce = mocker.patch.object(app, "announce")
    mocker.patch.object(app, "get_duration", return_value=0)

    app._after_lock_release(succeeded)

    announce.assert_called_once()
    args = announce.call_args.args
    assert args[0] % args[1:] == expected


@pytest.mark.parametrize(
    "rollback_ok,outcome", [(True, "rolled-back"), (False, "cancelled")]
)
def test_rollback_is_counted(cmd, mocker, rollback_ok, outcome):
    mocker.patch.object(cmd, "_rollback_k8s_stages", return_value=rollback_ok)
    cmd.metrics = mocker.Mock()

    cmd._rollback_and_mark_stage_failure("canaries", "checks-failed", {})

    cmd.metrics.sync_rollbacks.inc.assert_called_once_with(
        stage="canaries", reason="checks-failed", outcome=outcome
    )
