import json
import socket
from unittest import mock

import pytest
import requests

from scap import cli, etcd_health

THANOS_URL = "https://thanos-query.example"

HEALTHY_CONF_HOSTS = [
    {"metric": {"site": "eqiad"}, "value": [1797263793.888, "3"]},
    {"metric": {"site": "codfw"}, "value": [1797263793.888, "3"]},
]

FIRING_ALERT = {
    "metric": {
        "alertname": "EtcdReplicationDown",
        "alertstate": "firing",
        "instance": "conf1007:8000",
    },
    "value": [1797263793.888, "1"],
}


def thanos_response(body: dict) -> requests.Response:
    resp = requests.Response()
    resp.status_code = 200
    resp._content = json.dumps(body).encode()
    return resp


def vector_response(result: list) -> requests.Response:
    return thanos_response(
        {"status": "success", "data": {"resultType": "vector", "result": result}}
    )


def fake_get(conf_hosts, alerts):
    """Returns a requests.get replacement that serves Thanos query responses."""

    def get(url, params, **kwargs):
        assert url == f"{THANOS_URL}/api/v1/query"
        assert kwargs["headers"]["User-Agent"].startswith("scap/")
        if params["query"].startswith("ALERTS"):
            return vector_response(alerts)
        return vector_response(conf_hosts)

    return get


def test_find_problems_healthy(mocker):
    mocker.patch("requests.get", side_effect=fake_get(HEALTHY_CONF_HOSTS, []))
    assert etcd_health.find_problems(THANOS_URL, ["eqiad", "codfw"]) == []


def test_find_problems_reports_hosts_and_alerts(mocker):
    conf_hosts = [{"metric": {"site": "eqiad"}, "value": [1797263793.888, "2"]}]
    mocker.patch("requests.get", side_effect=fake_get(conf_hosts, [FIRING_ALERT]))

    assert etcd_health.find_problems(THANOS_URL, ["eqiad", "codfw"]) == [
        "Only 2 etcd conf hosts are up in eqiad (3 needed)",
        "No etcd conf hosts in codfw report to Prometheus",
        "EtcdReplicationDown is firing (conf1007:8000)",
    ]


def test_find_problems_rejects_failed_query(mocker):
    mocker.patch(
        "requests.get",
        return_value=thanos_response({"status": "error", "error": "bad query"}),
    )

    with pytest.raises(ValueError):
        etcd_health.find_problems(THANOS_URL, ["eqiad"])


@pytest.fixture
def app():
    app = cli.Application.factory(["sync-world"])
    app.setup()
    app.config["thanos_query_url"] = THANOS_URL
    app.config["k8s_clusters"] = "eqiad, codfw"
    app.metrics = mock.Mock()
    return app


def check_outcomes(app) -> list:
    """Returns the outcome of each recorded etcd health check."""
    return [
        c.kwargs["outcome"] for c in app.metrics.etcd_health_checks.inc.call_args_list
    ]


def test_check_etcd_health_disabled_without_url(app, mocker):
    app.config["thanos_query_url"] = None
    get = mocker.patch("requests.get")

    app._check_etcd_health()

    get.assert_not_called()
    assert check_outcomes(app) == []


def test_check_etcd_health_skipped_by_force(app, mocker):
    app.arguments.force = True
    get = mocker.patch("requests.get")

    app._check_etcd_health()

    get.assert_not_called()
    assert check_outcomes(app) == ["skipped"]


def test_check_etcd_health_healthy(app, mocker):
    mocker.patch("requests.get", side_effect=fake_get(HEALTHY_CONF_HOSTS, []))
    prompt = mocker.patch.object(app, "prompt_choices")

    app._check_etcd_health()

    prompt.assert_not_called()
    assert check_outcomes(app) == ["healthy"]


def test_check_etcd_health_unhealthy_exits(app, mocker):
    mocker.patch(
        "requests.get", side_effect=fake_get(HEALTHY_CONF_HOSTS, [FIRING_ALERT])
    )
    mocker.patch.object(app, "prompt_choices", return_value="x")

    with pytest.raises(SystemExit):
        app._check_etcd_health()

    assert check_outcomes(app) == ["unhealthy"]


def test_check_etcd_health_unhealthy_ignored(app, mocker):
    mocker.patch(
        "requests.get", side_effect=fake_get(HEALTHY_CONF_HOSTS, [FIRING_ALERT])
    )
    prompt = mocker.patch.object(app, "prompt_choices", return_value="i")

    app._check_etcd_health()

    prompt.assert_called_once()


def test_check_etcd_health_unreachable_retried(app, mocker):
    mocker.patch(
        "requests.get",
        side_effect=[
            requests.ConnectionError("connection refused"),
            vector_response(HEALTHY_CONF_HOSTS),
            vector_response([]),
        ],
    )
    prompt = mocker.patch.object(app, "prompt_choices", return_value="r")

    app._check_etcd_health()

    prompt.assert_called_once()
    assert check_outcomes(app) == ["query-failed", "healthy"]


@pytest.mark.parametrize(
    "os_error,expected",
    [
        (ConnectionRefusedError(111, "Connection refused"), "Connection refused"),
        (socket.gaierror(-2, "Name or service not known"), "Name or service not known"),
    ],
)
def test_describe_error_connection(mocker, os_error, expected):
    mocker.patch("urllib3.util.connection.create_connection", side_effect=os_error)

    with pytest.raises(requests.ConnectionError) as excinfo:
        requests.get(f"{THANOS_URL}/api/v1/query", proxies={"https": None})

    assert etcd_health.describe_error(excinfo.value) == expected


def test_describe_error_http_status():
    resp = requests.Response()
    resp.status_code = 503

    assert (
        etcd_health.describe_error(requests.HTTPError(response=resp))
        == "HTTP status 503"
    )
