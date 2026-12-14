# -*- coding: utf-8 -*-
"""
    scap.etcd_health
    ~~~~~~~~~~~~~~~~
    Checks the health of the etcd cluster that MediaWiki reads its runtime config from,
    as Thanos reports it
"""
import requests

from scap import utils


def _query(thanos_url: str, promql: str) -> list:
    """Returns the result vector of a Prometheus instant query."""
    resp = requests.get(
        f"{thanos_url}/api/v1/query",
        params={"query": promql},
        headers={"User-Agent": utils.USER_AGENT},
        timeout=10,
        verify="/etc/ssl/certs/ca-certificates.crt",
    )
    resp.raise_for_status()
    body = resp.json()
    if body.get("status") != "success":
        raise ValueError(f"query {promql!r} returned status {body.get('status')!r}")
    return body["data"]["result"]


def describe_error(error: Exception) -> str:
    """Returns a short description of an error from find_problems().

    The text of a requests exception holds the whole query URL. This returns
    the cause instead, e.g. "Connection refused".

    >>> describe_error(ValueError("query 'x' returned status 'error'"))
    "query 'x' returned status 'error'"
    """
    if isinstance(error, requests.Timeout):
        return "timed out"
    if isinstance(error, requests.HTTPError):
        return f"HTTP status {error.response.status_code}"
    return _root_os_error(error) or str(error)


def _root_os_error(error: BaseException):
    """Returns the message of the innermost OSError under `error`, or None."""
    for cause in (
        *error.args,
        getattr(error, "reason", None),
        error.__cause__,
        error.__context__,
    ):
        if isinstance(cause, BaseException):
            res = _root_os_error(cause)
            if res:
                return res
    if isinstance(error, OSError) and error.strerror:
        return error.strerror
    return None


def _conf_host_problems(result: list, sites: list) -> list:
    """Returns a description of each site with too few etcd conf hosts up.

    A site that is missing from the result counts as a failure.

    >>> result = [
    ...     {"metric": {"site": "eqiad"}, "value": [1797263793.888, "3"]},
    ...     {"metric": {"site": "codfw"}, "value": [1797263793.888, "2"]},
    ... ]
    >>> _conf_host_problems(result, ["eqiad", "codfw", "esams"])
    ['Only 2 etcd conf hosts are up in codfw (3 needed)', 'No etcd conf hosts in esams report to Prometheus']
    """
    min_up = 3
    up_by_site = {r["metric"].get("site"): int(float(r["value"][1])) for r in result}

    res = []
    for site in sites:
        if site not in up_by_site:
            res.append(f"No etcd conf hosts in {site} report to Prometheus")
        elif up_by_site[site] < min_up:
            res.append(
                f"Only {up_by_site[site]} etcd conf hosts are up in {site} ({min_up} needed)"
            )
    return res


def _alert_problems(result: list) -> list:
    """Returns a description of each firing alert.

    >>> _alert_problems([
    ...     {"metric": {"alertname": "EtcdReplicationLag", "instance": "conf2004:8000"}},
    ... ])
    ['EtcdReplicationLag is firing (conf2004:8000)']
    """
    return [
        f"{r['metric']['alertname']} is firing ({r['metric'].get('instance', 'unknown instance')})"
        for r in result
    ]


def find_problems(thanos_url: str, sites: list) -> list:
    """Returns a description of each etcd health problem, or an empty list.

    Raises requests.RequestException, ValueError or KeyError when Thanos
    cannot be queried or responds with something unexpected.
    """
    conf_hosts = _query(
        thanos_url, 'sum by (site) (up{job="etcd", instance=~"conf.*"})'
    )
    alerts = _query(
        thanos_url,
        'ALERTS{alertstate="firing", alertname=~"EtcdReplicationDown|EtcdReplicationLag"}',
    )
    return _conf_host_problems(conf_hosts, sites) + _alert_problems(alerts)
