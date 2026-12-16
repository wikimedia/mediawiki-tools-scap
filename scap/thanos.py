# -*- coding: utf-8 -*-
"""
    scap.thanos
    ~~~~~~~~~~~
    Queries Thanos
"""
import requests

from scap import utils


def query(thanos_url: str, promql: str, time=None, dedup=False) -> list:
    """Returns the result vector of a Prometheus instant query.

    `time` is the Unix time to evaluate the query at, instead of now. `dedup`
    merges the series that redundant Prometheus servers report.
    """
    params = {"query": promql}
    if time is not None:
        params["time"] = time
    if dedup:
        params["dedup"] = "true"

    resp = requests.get(
        f"{thanos_url}/api/v1/query",
        params=params,
        headers={"User-Agent": utils.USER_AGENT},
        timeout=10,
        verify="/etc/ssl/certs/ca-certificates.crt",
    )
    resp.raise_for_status()
    body = resp.json()
    if body.get("status") != "success":
        raise ValueError(f"query {promql!r} returned status {body.get('status')!r}")
    return body["data"]["result"]
