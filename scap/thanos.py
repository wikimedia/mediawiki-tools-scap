# -*- coding: utf-8 -*-
"""
    scap.thanos
    ~~~~~~~~~~~
    Queries Thanos
"""
import requests

from scap import utils


def query(thanos_url: str, promql: str) -> list:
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
