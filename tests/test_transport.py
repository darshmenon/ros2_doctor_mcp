from ros2_doctor_mcp import server


def test_default_is_stdio(monkeypatch):
    calls = []
    monkeypatch.setattr(server.mcp, "run", lambda *a, **k: calls.append((a, k)))
    server.main([])
    assert calls == [((), {})]


def test_http_binds_localhost_by_default(monkeypatch):
    calls = []
    monkeypatch.setattr(server.mcp, "run", lambda *a, **k: calls.append((a, k)))
    server.main(["--transport", "streamable-http", "--port", "9123"])
    (a, k), = calls
    assert k["transport"] == "streamable-http"
    assert k.get("host", "127.0.0.1") == "127.0.0.1"
