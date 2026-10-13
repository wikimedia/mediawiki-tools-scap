import argparse
import contextlib
from datetime import datetime, timezone
import logging
import os
import re
import textwrap
import threading
from unittest import mock

import pytest

import scap.deploy_service
from scap import interaction, kubernetes, lock, utils
from scap.deploy_service import (
    DeployService,
    DeploymentGroup,
    GroupChecks,
    HelmfileCommand,
    Rollback,
    InvalidDeployServiceConfig,
    load_cluster_groups,
    load_primary_datacenter,
    load_service_catalog,
    plan,
    release_choices,
    select_release,
)

SERVICE_CATALOG = """
services:
  eventstreams:
    cluster_group: wikikube
    namespaces:
      eventstreams:
        environments:
          - staging
          - codfw
          - eqiad
  api2:
    cluster_group: dse-k8s
    namespaces:
      api2:
        environments:
          - dse-k8s-eqiad
"""

CLUSTER_GROUPS = """
wikikube:
  environments:
    staging-codfw:
      datacenter: codfw
      type: staging
    staging-eqiad:
      datacenter: eqiad
      type: staging
      aliases: [staging]
    codfw:
      datacenter: codfw
      type: production
    eqiad:
      datacenter: eqiad
      type: production
  environment_stages: [canary, default]
  environment_default_stage: default

dse-k8s:
  dir: dse-k8s-services
  environments:
    dse-k8s-codfw:
      datacenter: codfw
      type: production
    dse-k8s-eqiad:
      datacenter: eqiad
      type: production
  environment_stages: [canary, default]
  environment_default_stage: default
"""

CONFTOOL_STATE = """
mw:
  primary_dc: eqiad
  read_only:
    codfw: false
    eqiad: false
"""

SHELLBOX = """
cluster_group: wikikube
namespaces:
  shellbox:
    environments:
      - staging
      - codfw:
          releases:
            - canary:
                stage: canary
            - production
      - eqiad:
          releases:
            - canary:
                stage: canary
            - production
"""


def write(tmp_path, name, contents) -> str:
    path = os.path.join(tmp_path, name)
    with open(path, "w") as f:
        f.write(contents)
    return path


@pytest.fixture
def cluster_groups(tmp_path):
    return load_cluster_groups(
        write(tmp_path, "cluster-groups.yaml", CLUSTER_GROUPS), "services"
    )


def load(tmp_path, cluster_groups, contents, service="shellbox"):
    """Load `contents` as the config of the named service in a service catalog."""
    catalog = load_service_catalog(
        write(
            tmp_path,
            "service-catalog.yaml",
            f"services:\n  {service}:\n"
            + textwrap.indent(contents.strip("\n"), "    "),
        ),
        cluster_groups,
    )
    if service in catalog.errors:
        raise InvalidDeployServiceConfig(catalog.errors[service])
    return catalog.services[service]


def commands(service_config, primary_datacenter="eqiad"):
    """Returns (directory, command) pairs, with "/" as the deployments dir."""
    return [
        (command.directory, " ".join(command.apply_command()))
        for group in plan(service_config, primary_datacenter, "/", 5).values()
        for command in group
    ]


def test_load_cluster_groups(cluster_groups):
    assert sorted(cluster_groups) == ["dse-k8s", "wikikube"]
    group = cluster_groups["wikikube"]
    assert list(group.environments) == [
        "staging-codfw",
        "staging-eqiad",
        "codfw",
        "eqiad",
    ]
    assert group.environment_stages == ["canary", "default"]
    assert group.environment_default_stage == "default"
    assert group.dir == "services"
    assert cluster_groups["dse-k8s"].dir == "dse-k8s-services"
    assert group.resolve("staging", "a test").name == "staging-eqiad"
    assert group.resolve("codfw", "a test").type == "production"


def test_load_cluster_groups_accepts_uppercase_types(tmp_path):
    """The uppercase types of the puppet catalog load as the lowercase ones."""
    contents = CLUSTER_GROUPS.replace("type: staging", "type: STAGING").replace(
        "type: production", "type: PRODUCTION"
    )
    group = load_cluster_groups(
        write(tmp_path, "cluster-groups.yaml", contents), "services"
    )["wikikube"]
    assert group.resolve("staging", "a test").type == "staging"
    assert group.resolve("codfw", "a test").type == "production"


def test_load_service_catalog(tmp_path, cluster_groups):
    """Every service in the catalog is parsed, and may use a different cluster group."""
    catalog = load_service_catalog(
        write(tmp_path, "service-catalog.yaml", SERVICE_CATALOG), cluster_groups
    )
    assert list(catalog.services) == ["eventstreams", "api2"]
    assert catalog.errors == {}
    assert catalog.services["eventstreams"].cluster_group.name == "wikikube"
    assert catalog.services["api2"].cluster_group.name == "dse-k8s"
    assert commands(catalog.services["api2"]) == [
        ("/dse-k8s-services/api2", "helmfile -e dse-k8s-eqiad apply --context 5")
    ]


@pytest.mark.parametrize(
    "contents,expected",
    [
        ("services: {}\n", "defines no services"),
        ("services:\n  - shellbox\n", "the services of .* must be a mapping"),
        ("shellbox: {}\n", r"unexpected key\(s\): shellbox"),
    ],
)
def test_invalid_service_catalog(tmp_path, cluster_groups, contents, expected):
    with pytest.raises(InvalidDeployServiceConfig, match=expected):
        load_service_catalog(
            write(tmp_path, "service-catalog.yaml", contents), cluster_groups
        )


@pytest.mark.parametrize(
    "contents,expected",
    [
        ("services:\n  shellbox:\n", "service shellbox of .* must be a mapping"),
        (
            "services:\n  shellbox:\n    dir: shellbox\n",
            r"service shellbox of .* has unexpected key\(s\): dir",
        ),
    ],
)
def test_invalid_service_entry(tmp_path, cluster_groups, contents, expected):
    """A service entry with an error is reported, not raised."""
    catalog = load_service_catalog(
        write(tmp_path, "service-catalog.yaml", contents), cluster_groups
    )
    assert catalog.services == {}
    assert re.search(expected, catalog.errors["shellbox"])


def test_an_invalid_service_leaves_the_others_deployable(tmp_path, cluster_groups):
    """One bad entry held up every service.  T441311"""
    catalog = load_service_catalog(
        write(
            tmp_path,
            "service-catalog.yaml",
            """
services:
  eventstreams:
    cluster_group: wikikube
    namespaces:
      eventstreams:
        environments:
          - staging
  api2:
    cluster_group: dse-k8s
    namespaces:
      api2:
        environments:
          - dse-k8s-eqiad:
              releases:
                - production:
                    stage: NO-SUCH-STAGE
""",
        ),
        cluster_groups,
    )
    assert list(catalog.services) == ["eventstreams"]
    assert "NO-SUCH-STAGE" in catalog.errors["api2"]


def test_load_primary_datacenter(tmp_path):
    assert (
        load_primary_datacenter(write(tmp_path, "conftool.yaml", CONFTOOL_STATE))
        == "eqiad"
    )


def test_plan(tmp_path, cluster_groups):
    """Staging first, then production; within a type, stage by stage, primary datacenter last."""
    assert commands(load(tmp_path, cluster_groups, SHELLBOX)) == [
        ("/services/shellbox", "helmfile -e staging apply --context 5"),
        (
            "/services/shellbox",
            "helmfile -e codfw --selector name=canary apply --context 5",
        ),
        (
            "/services/shellbox",
            "helmfile -e eqiad --selector name=canary apply --context 5",
        ),
        (
            "/services/shellbox",
            "helmfile -e codfw --selector name=production apply --context 5",
        ),
        (
            "/services/shellbox",
            "helmfile -e eqiad --selector name=production apply --context 5",
        ),
    ]


def test_plan_names_the_group_of_each_step(tmp_path, cluster_groups):
    """The plan is keyed by group, in the order that the groups deploy.

    The key holds the name of the environment, and not the alias that the
    service uses for it ("staging" here).
    """
    steps = plan(load(tmp_path, cluster_groups, SHELLBOX), "eqiad", "/", 5)

    assert list(steps) == [
        DeploymentGroup("staging-eqiad", "default"),
        DeploymentGroup("codfw", "canary"),
        DeploymentGroup("eqiad", "canary"),
        DeploymentGroup("codfw", "default"),
        DeploymentGroup("eqiad", "default"),
    ]
    assert [
        command.environment
        for command in steps[DeploymentGroup("staging-eqiad", "default")]
    ] == ["staging"]


def test_diff_job_of_each_command(tmp_path, cluster_groups):
    """Each apply command has a diff job with the same selectors."""
    commands = [
        command
        for group in plan(
            load(tmp_path, cluster_groups, SHELLBOX), "eqiad", "/", 5
        ).values()
        for command in group
    ]
    jobs = [command.diff_job() for command in commands]
    assert [" ".join(job.command) for job in jobs] == [
        "helmfile -e staging diff --context 5 --detailed-exitcode --suppress-secrets",
        "helmfile -e codfw --selector name=canary diff --context 5 --detailed-exitcode --suppress-secrets",
        "helmfile -e eqiad --selector name=canary diff --context 5 --detailed-exitcode --suppress-secrets",
        "helmfile -e codfw --selector name=production diff --context 5 --detailed-exitcode --suppress-secrets",
        "helmfile -e eqiad --selector name=production diff --context 5 --detailed-exitcode --suppress-secrets",
    ]
    assert commands[0].label == "shellbox in staging (staging cluster)"
    # The job runs where the step does, and its group is the environment.
    assert jobs[0].directory == commands[0].directory
    assert jobs[0].group == "staging"
    assert jobs[0].label == "shellbox in staging (staging cluster)"


def test_label_names_the_release(tmp_path, cluster_groups):
    """Two releases of one namespace at one stage have different labels."""
    service_config = load(
        tmp_path,
        cluster_groups,
        """
cluster_group: wikikube
namespaces:
  shellbox:
    environments:
      - codfw:
          releases:
            - canary:
                stage: canary
            - canary-media:
                stage: canary
""",
    )
    (group,) = plan(service_config, "eqiad", "/", 5).values()
    assert [command.label for command in group] == [
        "canary release of shellbox in codfw (production cluster, canary stage)",
        "canary-media release of shellbox in codfw (production cluster, canary stage)",
    ]
    # A step that names a release does not repeat it.
    assert group[0].release_label("canary") == group[0].label
    # A step that deploys every release names the one that is rolling back.
    step = next(
        iter(plan(load(tmp_path, cluster_groups, SHELLBOX), "eqiad", "/", 5).values())
    )[0]
    assert (
        step.release_label("main")
        == "main release of shellbox in staging (staging cluster)"
    )


def test_releases_of_names_the_release_and_its_namespace(tmp_path, cluster_groups):
    """A step that deploys every release of a namespace is named by the namespace alone."""
    service_config = load(
        tmp_path,
        cluster_groups,
        """
cluster_group: wikikube
namespaces:
  shellbox:
    environments:
      - codfw:
          releases:
            - canary:
                stage: canary
            - canary-media:
                stage: canary
  shellbox-media:
    environments:
      - codfw
""",
    )
    groups = plan(service_config, "eqiad", "/", 5)
    assert scap.deploy_service._releases_of(
        groups[DeploymentGroup("codfw", "canary")]
    ) == ["canary release of shellbox", "canary-media release of shellbox"]
    assert scap.deploy_service._releases_of(
        groups[DeploymentGroup("codfw", "default")]
    ) == ["shellbox-media"]


def test_plan_namespace_selects_the_helmfile_directory(tmp_path, cluster_groups):
    service_config = load(
        tmp_path,
        cluster_groups,
        """
cluster_group: wikikube
namespaces:
  shellbox-media:
    environments:
      - codfw
      - eqiad
  shellbox-syntaxhighlight:
    environments:
      - eqiad
""",
    )
    assert commands(service_config) == [
        ("/services/shellbox-media", "helmfile -e codfw apply --context 5"),
        ("/services/shellbox-media", "helmfile -e eqiad apply --context 5"),
        ("/services/shellbox-syntaxhighlight", "helmfile -e eqiad apply --context 5"),
    ]


def test_plan_for_a_cluster_group_without_staging(tmp_path, cluster_groups):
    service_config = load(
        tmp_path,
        cluster_groups,
        """
cluster_group: dse-k8s
namespaces:
  api2:
    environments:
      - dse-k8s-codfw:
          releases:
            - canary:
                stage: canary
            - main
      - dse-k8s-eqiad
""",
    )
    assert commands(service_config) == [
        (
            "/dse-k8s-services/api2",
            "helmfile -e dse-k8s-codfw --selector name=canary apply --context 5",
        ),
        (
            "/dse-k8s-services/api2",
            "helmfile -e dse-k8s-codfw --selector name=main apply --context 5",
        ),
        ("/dse-k8s-services/api2", "helmfile -e dse-k8s-eqiad apply --context 5"),
    ]


def test_plan_honors_primary_datacenter(tmp_path, cluster_groups):
    service_config = load(tmp_path, cluster_groups, SHELLBOX)
    assert commands(service_config, primary_datacenter="codfw") == [
        ("/services/shellbox", "helmfile -e staging apply --context 5"),
        (
            "/services/shellbox",
            "helmfile -e eqiad --selector name=canary apply --context 5",
        ),
        (
            "/services/shellbox",
            "helmfile -e codfw --selector name=canary apply --context 5",
        ),
        (
            "/services/shellbox",
            "helmfile -e eqiad --selector name=production apply --context 5",
        ),
        (
            "/services/shellbox",
            "helmfile -e codfw --selector name=production apply --context 5",
        ),
    ]


def test_plan_honors_environment_stages_order(tmp_path):
    cluster_groups = load_cluster_groups(
        write(
            tmp_path,
            "cluster-groups.yaml",
            CLUSTER_GROUPS.replace(
                "environment_stages: [canary, default]",
                "environment_stages: [default, canary]",
            ),
        ),
        "services",
    )
    assert commands(load(tmp_path, cluster_groups, SHELLBOX)) == [
        ("/services/shellbox", "helmfile -e staging apply --context 5"),
        (
            "/services/shellbox",
            "helmfile -e codfw --selector name=production apply --context 5",
        ),
        (
            "/services/shellbox",
            "helmfile -e eqiad --selector name=production apply --context 5",
        ),
        (
            "/services/shellbox",
            "helmfile -e codfw --selector name=canary apply --context 5",
        ),
        (
            "/services/shellbox",
            "helmfile -e eqiad --selector name=canary apply --context 5",
        ),
    ]


def test_plan_with_cluster_group_specific_stage_names(tmp_path):
    """Stage names are whatever the cluster group declares, and the default stage
    is the one an environment with no releases is deployed at."""
    cluster_groups = load_cluster_groups(
        write(
            tmp_path,
            "cluster-groups.yaml",
            """
ml-serve:
  dir: ml-services
  environments:
    ml-serve-codfw:
      datacenter: codfw
      type: production
    ml-serve-eqiad:
      datacenter: eqiad
      type: production
  environment_stages: [experimental, rollout]
  environment_default_stage: rollout
""",
        ),
        "services",
    )
    service_config = load(
        tmp_path,
        cluster_groups,
        """
cluster_group: ml-serve
namespaces:
  revscoring:
    environments:
      - ml-serve-codfw:
          releases:
            - trial:
                stage: experimental
            - main
      - ml-serve-eqiad
""",
        service="revscoring",
    )
    assert commands(service_config) == [
        (
            "/ml-services/revscoring",
            "helmfile -e ml-serve-codfw --selector name=trial apply --context 5",
        ),
        (
            "/ml-services/revscoring",
            "helmfile -e ml-serve-codfw --selector name=main apply --context 5",
        ),
        ("/ml-services/revscoring", "helmfile -e ml-serve-eqiad apply --context 5"),
    ]


@pytest.mark.parametrize(
    "contents,expected",
    [
        (
            CLUSTER_GROUPS.replace("type: staging", "type: TESTING", 1),
            "must be one of staging, production",
        ),
        (
            CLUSTER_GROUPS.replace("[canary, default]", "[canary, canary]"),
            "contains duplicate entries",
        ),
        (
            CLUSTER_GROUPS.replace("environment_default_stage: default", "", 1),
            "environment_default_stage of cluster group wikikube must be a non-empty string",
        ),
        (
            CLUSTER_GROUPS.replace("environment_default_stage: default", "x: 1", 1),
            r"unexpected key\(s\): x",
        ),
        (
            CLUSTER_GROUPS.replace(
                "environment_default_stage: default",
                "environment_default_stage: production",
                1,
            ),
            "must be one of its environment_stages \\(canary, default\\), not 'production'",
        ),
        (
            CLUSTER_GROUPS.replace("dir: dse-k8s-services", "dir: []"),
            "the dir of cluster group dse-k8s must be a non-empty string",
        ),
        (
            CLUSTER_GROUPS.replace("aliases: [staging]", "aliases: [codfw]"),
            "'codfw' refers to more than one environment",
        ),
        (
            CLUSTER_GROUPS.replace("      datacenter: codfw\n", "", 1),
            "datacenter of environment staging-codfw",
        ),
        (
            CLUSTER_GROUPS.replace("  environment_stages: [canary, default]\n", ""),
            "environment_stages of cluster group wikikube must be a non-empty list",
        ),
        (
            CLUSTER_GROUPS.replace("aliases:", "alias:"),
            r"unexpected key\(s\): alias",
        ),
    ],
)
def test_invalid_cluster_groups(tmp_path, contents, expected):
    with pytest.raises(InvalidDeployServiceConfig, match=expected):
        load_cluster_groups(
            write(tmp_path, "cluster-groups.yaml", contents), "services"
        )


@pytest.mark.parametrize(
    "contents,expected",
    [
        (
            SHELLBOX.replace("cluster_group: wikikube", "cluster_group: dse"),
            "undefined cluster group 'dse'",
        ),
        (
            SHELLBOX.replace("      - staging", "      - testing"),
            "names environment 'testing'",
        ),
        (
            SHELLBOX.replace(
                "      - staging", "      - staging\n      - staging-eqiad"
            ),
            "both refer to environment staging-eqiad",
        ),
        (
            SHELLBOX.replace("stage: canary", "stage: TESTSERVERS"),
            "must be one of canary, default",
        ),
        (
            SHELLBOX.replace(
                "            - production",
                "            - production\n          release: {}",
                1,
            ),
            r"unexpected key\(s\): release",
        ),
        (
            "cluster_group: wikikube\nnamespaces: {}\n",
            "defines no namespaces",
        ),
        (
            "cluster_group: wikikube\nnamespaces:\n  shellbox:\n    environments:\n      - staging:\n          releases: []\n",
            "omit the key to deploy all releases",
        ),
    ],
)
def test_invalid_service_config(tmp_path, cluster_groups, contents, expected):
    with pytest.raises(InvalidDeployServiceConfig, match=expected):
        load(tmp_path, cluster_groups, contents)


def test_steps_that_run_at_the_same_time(tmp_path, cluster_groups):
    """The namespaces of one environment deploy at the same time."""
    service_config = load(
        tmp_path,
        cluster_groups,
        """
cluster_group: wikikube
namespaces:
  shellbox:
    environments:
      - codfw:
          releases:
            - canary:
                stage: canary
            - main
      - eqiad
  shellbox-media:
    environments:
      - codfw:
          releases:
            - canary:
                stage: canary
            - main
      - eqiad
""",
    )
    assert [
        (
            group[0].environment_type,
            group[0].stage,
            group[0].environment,
            [command.namespace for command in group],
        )
        for group in plan(service_config, "eqiad", "/", 5).values()
    ] == [
        ("production", "canary", "codfw", ["shellbox", "shellbox-media"]),
        ("production", "default", "codfw", ["shellbox", "shellbox-media"]),
        ("production", "default", "eqiad", ["shellbox", "shellbox-media"]),
    ]


def _app(tmp_path, **arguments):
    """A DeployService that reads its config from tmp_path."""
    app = DeployService("deploy-service")
    app.arguments = argparse.Namespace(
        **{
            "service": "shellbox",
            "message": "(no justification provided)",
            # arg.py defines this for every command that announces.
            "no_log_message": False,
            "dry_run": False,
            "confirm_diffs": False,
            "release": None,
            **arguments,
        }
    )
    app.config = {
        "cluster_groups_file": write(tmp_path, "cluster-groups.yaml", CLUSTER_GROUPS),
        "helmfile_default_cluster_dir": "services",
        "service_catalog_file": write(
            tmp_path,
            "service-catalog.yaml",
            "services:\n  shellbox:\n" + textwrap.indent(SHELLBOX.strip("\n"), "    "),
        ),
        "conftool_state_file": write(tmp_path, "conftool.yaml", CONFTOOL_STATE),
        "helmfile_deployments_dir": "/",
        "k8s_helmfile_diff_context_lines": 5,
        "k8s_max_concurrent_deployments_per_cluster": 2,
        "lock_dir": "/var/lock",
        # main() sets this umask, so keep the umask of the test process.
        "umask": utils.get_umask(),
    }
    return app


@contextlib.contextmanager
def _no_lock(*args, **kwargs):
    """The lock of the service, for a test that does not need one."""
    yield


def test_main_locks_the_service(tmp_path, monkeypatch):
    """Two deployments of one service do not run at the same time.

    The message of the command line is the reason of the lock, for whoever
    waits.
    """
    app = _app(tmp_path, message="T435419 new images")
    locked = []

    class FakeLock:
        def __init__(self, lock_file, **kwargs):
            locked.append((lock_file, kwargs))

        def __enter__(self):
            return self

        def __exit__(self, *args):
            return False

    monkeypatch.setattr(lock, "Lock", FakeLock)
    monkeypatch.setattr(app, "_deploy", lambda steps: "success")
    monkeypatch.setattr(app, "_assert_helmfile_dirs_exist", lambda steps: None)
    monkeypatch.setattr(app, "_assert_releases_exist", lambda steps: None)

    assert app.main() == 0
    assert len(locked) == 1
    lock_file, arguments = locked[0]
    assert lock_file == "/var/lock/scap.deploy-service.shellbox.lock"
    assert arguments["reason"] == "T435419 new images"
    assert arguments["name"] == "deploy-service"


def test_main_asks_for_a_message(tmp_path, monkeypatch):
    """A command line with no message asks for one, and the lock reports it."""
    app = _app(tmp_path)
    locked = []
    prompts = []

    class FakeLock:
        def __init__(self, lock_file, **kwargs):
            locked.append((lock_file, kwargs))

        def __enter__(self):
            return self

        def __exit__(self, *args):
            return False

    def input_line(prompt):
        prompts.append(prompt)
        return "T435419 new images"

    monkeypatch.setattr(lock, "Lock", FakeLock)
    monkeypatch.setattr(app, "input_line", input_line)
    monkeypatch.setattr(app, "_deploy", lambda steps: "success")
    monkeypatch.setattr(app, "_assert_helmfile_dirs_exist", lambda steps: None)
    monkeypatch.setattr(app, "_assert_releases_exist", lambda steps: None)

    assert app.main() == 0
    assert prompts == ["Log message (press enter for none): "]
    assert locked[0][1]["reason"] == "T435419 new images"


def _announcements(app, monkeypatch):
    """Collects the SAL announcements of an application."""
    said = []
    monkeypatch.setattr(app, "announce", lambda *args: said.append(args[0] % args[1:]))
    monkeypatch.setattr(
        app, "announce_final", lambda *args: said.append(args[0] % args[1:])
    )
    return said


CHECKS = """
checks:
  # "staging" is an alias of the staging-eqiad environment.
  staging:
    default:
      - commands:
          - httpbb --host=shellbox.staging /srv/tests/shellbox.yaml
  codfw:
    canary:
      - commands:
          - httpbb --host=shellbox-canary.codfw /srv/tests/shellbox.yaml
      - manual: Check the dashboards of shellbox
    default:
      - commands:
          - httpbb --host=shellbox.codfw /srv/tests/shellbox.yaml
          - check-graphs shellbox
      - commands:
          # A duplicate of a command of the check above.
          - check-graphs shellbox
  eqiad:
    default:
      - commands:
          - httpbb --host=shellbox.eqiad /srv/tests/shellbox.yaml
      # No question: the deployer is asked about the group by name.
      - manual:
"""

SHELLBOX_WITH_CHECKS = CHECKS + SHELLBOX


def test_load_checks(tmp_path, cluster_groups):
    """The checks of a service are the commands of one environment at one stage.

    An alias names the environment that it refers to.
    """
    service_config = load(tmp_path, cluster_groups, SHELLBOX_WITH_CHECKS)

    assert service_config.checks == {
        DeploymentGroup("staging-eqiad", "default"): GroupChecks(
            ["httpbb --host=shellbox.staging /srv/tests/shellbox.yaml"], []
        ),
        DeploymentGroup("codfw", "canary"): GroupChecks(
            ["httpbb --host=shellbox-canary.codfw /srv/tests/shellbox.yaml"],
            ["Check the dashboards of shellbox"],
        ),
        DeploymentGroup("codfw", "default"): GroupChecks(
            [
                "httpbb --host=shellbox.codfw /srv/tests/shellbox.yaml",
                "check-graphs shellbox",
            ],
            [],
        ),
        DeploymentGroup("eqiad", "default"): GroupChecks(
            ["httpbb --host=shellbox.eqiad /srv/tests/shellbox.yaml"], [""]
        ),
    }


def test_load_checks_of_a_service_that_defines_none(tmp_path, cluster_groups):
    assert load(tmp_path, cluster_groups, SHELLBOX).checks == {}


@pytest.mark.parametrize(
    "contents,message",
    [
        # An environment that the cluster group does not define.
        (
            "checks:\n  nowhere:\n    default:\n      - commands: [true]\n",
            "names environment 'nowhere'",
        ),
        # Two names of one environment.
        (
            "checks:\n  staging:\n    default: []\n"
            "  staging-eqiad:\n    default: []\n",
            "both refer to environment",
        ),
        # A stage that the cluster group does not define.
        (
            "checks:\n  codfw:\n    staging:\n      - commands: [true]\n",
            "does not define",
        ),
        # A check type that scap does not run.
        (
            "checks:\n  codfw:\n    default:\n      - logstash_check: {threshold: 5}\n",
            "unsupported check type",
        ),
        # Two check types in one check.
        (
            "checks:\n  codfw:\n    default:\n      - commands: [true]\n        other: []\n",
            "exactly one check type",
        ),
        # A manual check that is not a question.
        (
            "checks:\n  codfw:\n    default:\n      - manual: [a, b]\n",
            "must be the question to ask",
        ),
        # Commands that are not a list of strings.
        (
            "checks:\n  codfw:\n    default:\n      - commands: true\n",
            "list of command strings",
        ),
        # The checks of a stage that are not a list.
        (
            "checks:\n  codfw:\n    default:\n      commands: [true]\n",
            "must be a list",
        ),
    ],
)
def test_load_checks_rejects(tmp_path, cluster_groups, contents, message):
    with pytest.raises(InvalidDeployServiceConfig, match=message):
        load(tmp_path, cluster_groups, contents + SHELLBOX)


def _app_with_checks(tmp_path, monkeypatch, **arguments):
    """A DeployService whose service declares a check for each stage."""
    app = _app(tmp_path, **arguments)
    app.config["service_catalog_file"] = write(
        tmp_path,
        "service-catalog.yaml",
        "services:\n  shellbox:\n"
        + textwrap.indent(SHELLBOX_WITH_CHECKS.strip("\n"), "    "),
    )
    monkeypatch.setattr(app, "lock", _no_lock)
    monkeypatch.setattr(app, "_assert_helmfile_dirs_exist", lambda steps: None)
    monkeypatch.setattr(app, "_assert_releases_exist", lambda steps: None)
    return app


def test_deploy_runs_the_checks_of_each_stage(tmp_path, monkeypatch):
    """The checks of a stage run after each group of that stage deploys."""
    app = _app_with_checks(tmp_path, monkeypatch)
    done = []

    monkeypatch.setattr(app, "_prepare", lambda command: [])
    monkeypatch.setattr(app, "prompt_choices", lambda *args, **kwargs: "c")
    monkeypatch.setattr(
        app,
        "_apply_until_it_works",
        lambda deployment_group, group: done.append(group[0].label) or None,
    )
    monkeypatch.setattr(
        scap.deploy_service.scap_checks,
        "execute",
        lambda checkslist, logger, concurrency: (
            done.append([check.command for check in checkslist]),
            (True, []),
        )[1],
    )

    assert app.main() == 0

    # Every group deploys, and the checks of its stage follow it.
    # One stage of every environment, and then the next stage. Each group runs
    # the checks of its own environment at its own stage, and a group that the
    # checks do not name runs none.
    assert done == [
        "shellbox in staging (staging cluster)",
        ["httpbb --host=shellbox.staging /srv/tests/shellbox.yaml"],
        "canary release of shellbox in codfw (production cluster, canary stage)",
        ["httpbb --host=shellbox-canary.codfw /srv/tests/shellbox.yaml"],
        "canary release of shellbox in eqiad (production cluster, canary stage)",
        "production release of shellbox in codfw (production cluster)",
        [
            "httpbb --host=shellbox.codfw /srv/tests/shellbox.yaml",
            "check-graphs shellbox",
        ],
        "production release of shellbox in eqiad (production cluster)",
        ["httpbb --host=shellbox.eqiad /srv/tests/shellbox.yaml"],
    ]


def test_deploy_stops_when_a_check_fails(tmp_path, monkeypatch):
    """A check that fails stops the deployment, and offers the same choices."""
    app = _app_with_checks(tmp_path, monkeypatch)
    rolled_back = []

    monkeypatch.setattr(app, "_prepare", lambda command: [])
    monkeypatch.setattr(
        app, "_apply_until_it_works", lambda deployment_group, group: None
    )
    monkeypatch.setattr(app, "_roll_back", lambda rollbacks: rolled_back.append(True))
    monkeypatch.setattr(
        scap.deploy_service.scap_checks,
        "execute",
        lambda checkslist, logger, concurrency: (False, []),
    )
    # The user rolls back what already deployed.
    monkeypatch.setattr(app, "retry_until", lambda *args, **kwargs: "b")
    app.metrics = mock.Mock()

    assert app.main() == 1
    assert rolled_back == [True]
    observe = app.metrics.service_deployment_duration.observe
    assert observe.call_args.kwargs["outcome"] == "rolled-back"


def test_deploy_continues_when_the_user_ignores_a_check(tmp_path, monkeypatch):
    """The deployment carries on, as a MediaWiki deployment does."""
    app = _app_with_checks(tmp_path, monkeypatch)
    deployed = []

    monkeypatch.setattr(app, "_prepare", lambda command: [])
    monkeypatch.setattr(app, "prompt_choices", lambda *args, **kwargs: "c")
    monkeypatch.setattr(
        app,
        "_apply_until_it_works",
        lambda deployment_group, group: deployed.append(group[0].label) or None,
    )
    monkeypatch.setattr(
        scap.deploy_service.scap_checks,
        "execute",
        lambda checkslist, logger, concurrency: (False, []),
    )
    monkeypatch.setattr(app, "retry_until", lambda *args, **kwargs: "i")

    assert app.main() == 0
    assert len(deployed) == 5


def test_deploy_asks_the_manual_checks(tmp_path, monkeypatch):
    """A deployer answers after the commands of the group pass."""
    app = _app_with_checks(tmp_path, monkeypatch)
    asked = []

    monkeypatch.setattr(app, "_prepare", lambda command: [])
    monkeypatch.setattr(
        app, "_apply_until_it_works", lambda deployment_group, group: None
    )
    monkeypatch.setattr(
        scap.deploy_service.scap_checks,
        "execute",
        lambda checkslist, logger, concurrency: (True, []),
    )
    monkeypatch.setattr(
        app,
        "prompt_choices",
        lambda question, choices, default: asked.append(question) or "c",
    )

    assert app.main() == 0

    # The question of the config, and the name of the group when it has none.
    assert [question.splitlines()[0] for question in asked] == [
        "Check the dashboards of shellbox.",
        "The deployment of eqiad at stage default is complete.",
    ]


def test_deploy_stops_when_a_manual_check_is_not_approved(tmp_path, monkeypatch):
    """The answer of the deployer stops the deployment, as a check that fails."""
    app = _app_with_checks(tmp_path, monkeypatch)
    rolled_back = []

    monkeypatch.setattr(app, "_prepare", lambda command: [])
    monkeypatch.setattr(
        app, "_apply_until_it_works", lambda deployment_group, group: None
    )
    monkeypatch.setattr(app, "_roll_back", lambda rollbacks: rolled_back.append(True))
    monkeypatch.setattr(
        scap.deploy_service.scap_checks,
        "execute",
        lambda checkslist, logger, concurrency: (True, []),
    )
    monkeypatch.setattr(app, "prompt_choices", lambda *args, **kwargs: "b")

    assert app.main() == 1
    assert rolled_back == [True]


def test_manual_check_of_a_session_with_no_terminal(tmp_path, monkeypatch):
    """Nobody can answer, so the deployment rolls back."""
    app = _app_with_checks(tmp_path, monkeypatch)
    rolled_back = []

    monkeypatch.setattr(app, "_prepare", lambda command: [])
    monkeypatch.setattr(
        app, "_apply_until_it_works", lambda deployment_group, group: None
    )
    monkeypatch.setattr(app, "_roll_back", lambda rollbacks: rolled_back.append(True))
    monkeypatch.setattr(
        scap.deploy_service.scap_checks,
        "execute",
        lambda checkslist, logger, concurrency: (True, []),
    )
    monkeypatch.setattr(interaction, "interactive", lambda: False)

    assert app.main() == 1
    assert rolled_back == [True]


def test_main_rejects_checks_that_no_group_runs(tmp_path, monkeypatch):
    """A pair that deploys no release is a mistake of the catalog.

    The releases of the namespaces decide the groups of the plan, so the checks
    do not show such a mistake by themselves.
    """
    app = _app_with_checks(tmp_path, monkeypatch)
    app.config["service_catalog_file"] = write(
        tmp_path,
        "service-catalog.yaml",
        "services:\n  shellbox:\n"
        + textwrap.indent(
            # staging deploys every release at the default stage, so it has no
            # group at the canary stage.
            (
                "checks:\n  staging:\n    canary:\n      - commands: ['true']\n"
                + SHELLBOX
            ).strip("\n"),
            "    ",
        ),
    )

    with pytest.raises(InvalidDeployServiceConfig, match="which deploys no release"):
        app.main()


def test_main_announces_the_deployment(tmp_path, monkeypatch):
    """The entries of scap bracket the entries that helmfile makes."""
    app = _app(tmp_path, message="T435419 new images")
    said = _announcements(app, monkeypatch)
    monkeypatch.setattr(app, "lock", _no_lock)
    monkeypatch.setattr(app, "_assert_helmfile_dirs_exist", lambda steps: None)
    monkeypatch.setattr(app, "_assert_releases_exist", lambda steps: None)
    monkeypatch.setattr(app, "_deploy", lambda steps: "success")

    assert app.main() == 0
    assert said[0] == "Started scap deploy-service shellbox: T435419 new images"
    assert said[1].startswith(
        "Finished scap deploy-service shellbox: T435419 new images (duration: "
    )


def test_main_announces_a_deployment_that_failed(tmp_path, monkeypatch):
    """A status that is not zero ends the announcements with a failure."""
    app = _app(tmp_path, message="T435419 new images")
    said = _announcements(app, monkeypatch)
    monkeypatch.setattr(app, "lock", _no_lock)
    monkeypatch.setattr(app, "_assert_helmfile_dirs_exist", lambda steps: None)
    monkeypatch.setattr(app, "_assert_releases_exist", lambda steps: None)
    monkeypatch.setattr(app, "_deploy", lambda steps: "stopped")

    assert app.main() == 1
    assert said[1].startswith("Failed scap deploy-service shellbox: ")


def test_main_announces_a_deployment_that_stopped(tmp_path, monkeypatch):
    """An interrupt ends the announcements as well."""
    app = _app(tmp_path, message="T435419 new images")
    said = _announcements(app, monkeypatch)
    monkeypatch.setattr(app, "lock", _no_lock)
    monkeypatch.setattr(app, "_assert_helmfile_dirs_exist", lambda steps: None)
    monkeypatch.setattr(app, "_assert_releases_exist", lambda steps: None)

    def interrupt(steps):
        raise KeyboardInterrupt()

    monkeypatch.setattr(app, "_deploy", interrupt)

    with pytest.raises(KeyboardInterrupt):
        app.main()

    assert said[1].startswith("Failed scap deploy-service shellbox: ")


@pytest.mark.parametrize(
    "deploy,outcome,status",
    [
        (lambda steps: "success", "success", 0),
        (lambda steps: "rolled-back", "rolled-back", 1),
        (lambda steps: "stopped", "stopped", 1),
    ],
)
def test_main_records_the_deployment(tmp_path, monkeypatch, deploy, outcome, status):
    app = _app(tmp_path)
    app.metrics = mock.Mock()
    monkeypatch.setattr(app, "lock", _no_lock)
    monkeypatch.setattr(app, "_assert_helmfile_dirs_exist", lambda steps: None)
    monkeypatch.setattr(app, "_assert_releases_exist", lambda steps: None)
    monkeypatch.setattr(app, "_deploy", deploy)

    assert app.main() == status

    app.metrics.service_deployment_duration.observe.assert_called_once_with(
        mock.ANY, service="shellbox", outcome=outcome
    )


def test_main_records_a_deployment_that_raised(tmp_path, monkeypatch):
    app = _app(tmp_path)
    app.metrics = mock.Mock()
    monkeypatch.setattr(app, "lock", _no_lock)
    monkeypatch.setattr(app, "_assert_helmfile_dirs_exist", lambda steps: None)
    monkeypatch.setattr(app, "_assert_releases_exist", lambda steps: None)

    def interrupt(steps):
        raise KeyboardInterrupt()

    monkeypatch.setattr(app, "_deploy", interrupt)

    with pytest.raises(KeyboardInterrupt):
        app.main()

    app.metrics.service_deployment_duration.observe.assert_called_once_with(
        mock.ANY, service="shellbox", outcome="failure"
    )


def test_main_reports_a_diff_command_that_failed(tmp_path, monkeypatch):
    """A failed diff makes scap exit 1 after a deployment that worked."""
    app = _app(tmp_path, confirm_diffs=True)
    reviewed = []
    monkeypatch.setattr(app, "lock", _no_lock)
    monkeypatch.setattr(app, "_deploy", lambda steps: "success")
    monkeypatch.setattr(app, "_assert_helmfile_dirs_exist", lambda steps: None)
    monkeypatch.setattr(app, "_assert_releases_exist", lambda steps: None)
    monkeypatch.setattr(
        kubernetes.K8sRunner, "review_diffs", lambda self, jobs: len(reviewed)
    )

    assert app.main() == 0

    reviewed.append("one failure")
    assert app.main() == 1


def test_main_keeps_the_status_of_a_deployment_that_failed(tmp_path, monkeypatch):
    app = _app(tmp_path, confirm_diffs=True)
    monkeypatch.setattr(app, "lock", _no_lock)
    monkeypatch.setattr(app, "_deploy", lambda steps: "stopped")
    monkeypatch.setattr(app, "_assert_helmfile_dirs_exist", lambda steps: None)
    monkeypatch.setattr(app, "_assert_releases_exist", lambda steps: None)
    monkeypatch.setattr(kubernetes.K8sRunner, "review_diffs", lambda self, jobs: 0)
    assert app.main() == 1


def test_main_rejects_a_release_that_the_environment_does_not_install(
    tmp_path, monkeypatch
):
    """A name with a mistake stops the deployment before the first step."""
    app = _app(tmp_path)
    monkeypatch.setattr(app, "_assert_helmfile_dirs_exist", lambda steps: None)
    monkeypatch.setattr(
        kubernetes.K8sRunner, "installed_releases", lambda self, invocation: ["main"]
    )

    with pytest.raises(InvalidDeployServiceConfig, match="does not install"):
        app.main()


def _staging_installs_main(step):
    """The releases of a step, where the staging environment installs "main"."""
    return [step.release] if step.release else ["main"]


def test_release_choices(tmp_path, cluster_groups):
    """A step that deploys every release offers each release it installs."""
    steps = plan(load(tmp_path, cluster_groups, SHELLBOX), "eqiad", "/", 5)
    assert release_choices(steps, _staging_installs_main) == [
        "shellbox/canary",
        "shellbox/main",
        "shellbox/production",
    ]


def test_select_release_keeps_the_order_of_the_stages(tmp_path, cluster_groups):
    steps = select_release(
        plan(load(tmp_path, cluster_groups, SHELLBOX), "eqiad", "/", 5),
        "shellbox/canary",
        _staging_installs_main,
    )
    assert {
        group: [" ".join(command.apply_command()) for command in commands]
        for group, commands in steps.items()
    } == {
        DeploymentGroup("codfw", "canary"): [
            "helmfile -e codfw --selector name=canary apply --context 5"
        ],
        DeploymentGroup("eqiad", "canary"): [
            "helmfile -e eqiad --selector name=canary apply --context 5"
        ],
    }


def test_select_release_of_a_step_that_deploys_every_release(tmp_path, cluster_groups):
    """The step selects the chosen release."""
    steps = select_release(
        plan(load(tmp_path, cluster_groups, SHELLBOX), "eqiad", "/", 5),
        "shellbox/main",
        _staging_installs_main,
    )
    assert {
        group: [" ".join(command.apply_command()) for command in commands]
        for group, commands in steps.items()
    } == {
        DeploymentGroup("staging-eqiad", "default"): [
            "helmfile -e staging --selector name=main apply --context 5"
        ],
    }


def test_select_release_of_one_namespace(tmp_path, cluster_groups):
    """Two namespaces with a release of the same name deploy one of them."""
    (group,) = select_release(
        plan(load(tmp_path, cluster_groups, TWO_NAMESPACES), "eqiad", "/", 5),
        "shellbox-media/main",
        _staging_installs_main,
    ).values()
    assert [(command.namespace, command.release) for command in group] == [
        ("shellbox-media", "main")
    ]


def test_main_deploys_one_release(tmp_path, monkeypatch):
    app = _app(tmp_path, message="T442586 fix", release="shellbox/canary")
    said = _announcements(app, monkeypatch)
    deployed = []
    monkeypatch.setattr(app, "lock", _no_lock)
    monkeypatch.setattr(app, "_assert_helmfile_dirs_exist", lambda steps: None)
    monkeypatch.setattr(app, "_assert_releases_exist", lambda steps: None)
    monkeypatch.setattr(
        kubernetes.K8sRunner, "installed_releases", lambda self, invocation: ["main"]
    )
    monkeypatch.setattr(
        app, "_deploy", lambda steps: deployed.append(steps) or "success"
    )

    assert app.main() == 0
    assert list(deployed[0]) == [
        DeploymentGroup("codfw", "canary"),
        DeploymentGroup("eqiad", "canary"),
    ]
    assert said[0] == (
        "Started scap deploy-service --release shellbox/canary shellbox: T442586 fix"
    )


def test_main_rejects_a_release_that_the_service_does_not_deploy(tmp_path, monkeypatch):
    app = _app(tmp_path, release="shellbox/nosuch")
    monkeypatch.setattr(app, "_assert_helmfile_dirs_exist", lambda steps: None)
    monkeypatch.setattr(app, "_assert_releases_exist", lambda steps: None)
    monkeypatch.setattr(
        kubernetes.K8sRunner, "installed_releases", lambda self, invocation: ["main"]
    )

    with pytest.raises(
        InvalidDeployServiceConfig,
        match=re.escape(
            "shellbox has no release 'shellbox/nosuch' (known: shellbox/canary, "
            "shellbox/main, shellbox/production)"
        ),
    ):
        app.main()


def test_main_rejects_a_helmfile_directory_that_does_not_exist(tmp_path):
    """A cluster group that names the wrong directory stops the deployment.

    helmfile runs in the directory of the namespace, so a wrong "dir" raised
    FileNotFoundError at the first step.  T441310
    """
    app = _app(tmp_path)

    with pytest.raises(
        InvalidDeployServiceConfig, match="/services/shellbox does not exist"
    ):
        app.main()


TWO_NAMESPACES = """
cluster_group: wikikube
namespaces:
  shellbox:
    environments:
      - codfw:
          releases:
            - main
  shellbox-media:
    environments:
      - codfw:
          releases:
            - main
"""


def test_apply_retries_only_the_steps_that_failed(
    tmp_path, cluster_groups, monkeypatch
):
    """A retry deploys the steps that failed, and repairs them first."""
    app = _app(tmp_path)
    app.logger = logging.getLogger("test")
    monkeypatch.setattr(app, "prompt_choices", lambda *args, **kwargs: "r")

    repaired = []
    monkeypatch.setattr(
        app, "_repair", lambda command, release: repaired.append(release)
    )

    class FakeRunner:
        def releases(self, command):
            return [command.release]

    app.k8s = FakeRunner()

    (group,) = plan(
        load(tmp_path, cluster_groups, TWO_NAMESPACES), "eqiad", "/", 5
    ).values()
    failed = kubernetes.CommandResult(1, "", "Error: UPGRADE FAILED")
    ok = kubernetes.CommandResult(0, "", "")
    attempts = []

    def fake_apply(steps):
        attempts.append([command.namespace for command in steps])
        # The first namespace fails, and works when it runs again.
        return [
            ok if len(attempts) > 1 or command.namespace != "shellbox" else failed
            for command in steps
        ]

    monkeypatch.setattr(app, "_apply", fake_apply)

    assert app._apply_until_it_works(DeploymentGroup("eqiad", "canary"), group) is None
    assert attempts == [["shellbox", "shellbox-media"], ["shellbox"]]
    # The step that failed is repaired before it runs again.
    assert repaired == ["main"]


def test_apply_that_keeps_failing_rolls_back(tmp_path, cluster_groups, monkeypatch):
    """The user may stop the deployment, and choose what happens next."""
    app = _app(tmp_path)
    app.logger = logging.getLogger("test")
    monkeypatch.setattr(app, "prompt_choices", lambda *args, **kwargs: "b")
    failed = kubernetes.CommandResult(1, "", "Error: UPGRADE FAILED")
    monkeypatch.setattr(app, "_apply", lambda steps: [failed for _ in steps])

    (group,) = plan(
        load(tmp_path, cluster_groups, TWO_NAMESPACES), "eqiad", "/", 5
    ).values()
    assert app._apply_until_it_works(DeploymentGroup("eqiad", "canary"), group) == "b"


def _rollback(environment, namespace, release, revision=1):
    command = HelmfileCommand(
        "/services/shellbox",
        environment,
        None,
        5,
        "production",
        "production",
        namespace,
        "default",
    )
    return Rollback(
        command,
        release,
        kubernetes.RecordedRevision(
            revision, datetime(2026, 8, 21, tzinfo=timezone.utc)
        ),
    )


def test_roll_back_unwinds_the_later_group_first(tmp_path, monkeypatch):
    """The groups roll back in the reverse of the order that deployed them."""
    app = _app(tmp_path)
    app.logger = logging.getLogger("test")
    app.k8s = kubernetes.K8sRunner(app, app.logger)
    # The question of the rollback names the groups of the service.
    app.service_config = app._service_config("shellbox")
    monkeypatch.setattr(app, "prompt_user_for_confirmation", lambda *a, **k: True)
    monkeypatch.setattr(
        kubernetes.K8sRunner,
        "watch_releases",
        lambda self, invocations: contextlib.nullcontext({}),
    )

    rolled_back = []
    monkeypatch.setattr(
        app,
        "_roll_back_one",
        lambda rollback: rolled_back.append(rollback.release) or True,
    )

    app._roll_back(
        {
            DeploymentGroup("codfw", "canary"): [
                _rollback("codfw", "shellbox", "canary")
            ],
            DeploymentGroup("eqiad", "default"): [
                _rollback("eqiad", "shellbox", "production")
            ],
        }
    )
    assert rolled_back == ["production", "canary"]


def test_roll_back_question(tmp_path, monkeypatch):
    """The question names the groups, as the deployment reported them."""
    app = _app(tmp_path)
    app.logger = logging.getLogger("test")
    app.k8s = kubernetes.K8sRunner(app, app.logger)
    app.service_config = app._service_config("shellbox")
    asked = []
    monkeypatch.setattr(
        app,
        "prompt_user_for_confirmation",
        lambda question, default=None: asked.append(question) or False,
    )

    app._roll_back(
        {
            DeploymentGroup("staging-eqiad", "default"): [
                _rollback("staging", "shellbox", "main")
            ],
            DeploymentGroup("codfw", "canary"): [
                _rollback("codfw", "shellbox", "canary"),
                # The deployment installed this one, so the rollback removes it.
                _rollback("codfw", "shellbox-media", "canary", revision=None),
            ],
        }
    )

    assert asked == [
        "Roll back what was already deployed?\n"
        "    codfw (production cluster, canary stage): canary release of shellbox, "
        "canary release of shellbox-media\n"
        "        uninstalls canary release of shellbox-media\n"
        "    staging-eqiad (staging cluster): main release of shellbox"
    ]


def test_roll_back_of_one_group_runs_at_the_same_time(tmp_path, monkeypatch):
    """The releases of one group roll back together, as they deployed.

    The barrier only opens when two rollbacks are in it at once, so a rollback
    that waits for the one before it times out.
    """
    app = _app(tmp_path)
    app.logger = logging.getLogger("test")
    app.k8s = kubernetes.K8sRunner(app, app.logger)
    # The question of the rollback names the groups of the service.
    app.service_config = app._service_config("shellbox")
    monkeypatch.setattr(app, "prompt_user_for_confirmation", lambda *a, **k: True)
    monkeypatch.setattr(
        kubernetes.K8sRunner,
        "watch_releases",
        lambda self, invocations: contextlib.nullcontext({}),
    )

    barrier = threading.Barrier(2, timeout=10)
    monkeypatch.setattr(
        app, "_roll_back_one", lambda rollback: barrier.wait() is not None or True
    )

    app._roll_back(
        {
            DeploymentGroup("eqiad", "canary"): [
                _rollback("eqiad", "shellbox", "canary"),
                _rollback("eqiad", "shellbox-media", "canary"),
            ]
        }
    )
    assert not barrier.broken


def test_roll_back_announces_the_releases(tmp_path, monkeypatch):
    app = _app(tmp_path)
    app.logger = logging.getLogger("test")
    app.k8s = kubernetes.K8sRunner(app, app.logger)
    app.service_config = app._service_config("shellbox")
    said = _announcements(app, monkeypatch)
    monkeypatch.setattr(app, "prompt_user_for_confirmation", lambda *a, **k: True)
    monkeypatch.setattr(
        kubernetes.K8sRunner,
        "watch_releases",
        lambda self, invocations: contextlib.nullcontext({}),
    )
    monkeypatch.setattr(app, "_roll_back_one", lambda rollback: True)

    app._roll_back(
        {
            DeploymentGroup("eqiad", "canary"): [
                _rollback("eqiad", "shellbox", "canary"),
                _rollback("eqiad", "shellbox-media", "canary"),
            ]
        }
    )
    assert said == [
        "scap deploy-service shellbox: eqiad (production cluster, canary stage) "
        "Rolling back canary release of shellbox, canary release of shellbox-media"
    ]


def test_environments_as_a_list(tmp_path, cluster_groups):
    """An entry with no body deploys every release of the environment."""
    service_config = load(
        tmp_path,
        cluster_groups,
        """
cluster_group: wikikube
namespaces:
  shellbox:
    environments:
      - staging
      - codfw
      - eqiad
""",
    )
    assert commands(service_config) == [
        ("/services/shellbox", "helmfile -e staging apply --context 5"),
        ("/services/shellbox", "helmfile -e codfw apply --context 5"),
        ("/services/shellbox", "helmfile -e eqiad apply --context 5"),
    ]


def test_an_environment_of_the_list_names_its_releases(tmp_path, cluster_groups):
    service_config = load(
        tmp_path,
        cluster_groups,
        """
cluster_group: wikikube
namespaces:
  shellbox:
    environments:
      - staging
      - codfw:
          releases:
            - canary:
                stage: canary
            - main
""",
    )
    (staging,) = [
        env
        for ns in service_config.namespaces
        for name, env in ns.environments.items()
        if name == "staging-eqiad"
    ]
    (codfw,) = [
        env
        for ns in service_config.namespaces
        for name, env in ns.environments.items()
        if name == "codfw"
    ]

    # An entry with no body deploys every release.
    assert staging.releases == []
    assert [(r.name, r.stage) for r in codfw.releases] == [
        ("canary", "canary"),
        ("main", "default"),
    ]


def test_releases_as_a_list(tmp_path, cluster_groups):
    """A release is a name, or a mapping of one name to its body."""
    service_config = load(
        tmp_path,
        cluster_groups,
        """
cluster_group: wikikube
namespaces:
  shellbox:
    environments:
      - codfw:
          releases:
            - canary:
                stage: canary
            - main
""",
    )
    (ns,) = service_config.namespaces
    assert [(r.name, r.stage) for r in ns.environments["codfw"].releases] == [
        ("canary", "canary"),
        ("main", "default"),
    ]


@pytest.mark.parametrize(
    "contents,expected",
    [
        (
            # Two environments in one entry, from a wrong indentation.
            "environments:\n  - codfw:\n      releases:\n        - main\n"
            "    eqiad:\n      releases:\n        - main\n",
            "each entry of the environments of .* must name one environment",
        ),
        (
            "environments: eqiad\n",
            "the environments of .* must be a list",
        ),
        (
            # The mapping of name to body.  The list replaced it.
            "environments:\n  codfw:\n    releases:\n      main: {}\n",
            "the environments of .* must be a list",
        ),
        (
            "environments:\n  - codfw:\n      releases: main\n",
            "the releases of .* must be a list",
        ),
        (
            "environments:\n  - codfw:\n      releases:\n        - main: bad\n",
            "release main of .* must be a mapping",
        ),
    ],
)
def test_invalid_environment_list(tmp_path, cluster_groups, contents, expected):
    with pytest.raises(InvalidDeployServiceConfig, match=expected):
        load(
            tmp_path,
            cluster_groups,
            "cluster_group: wikikube\nnamespaces:\n  shellbox:\n"
            + textwrap.indent(contents, "    "),
        )
