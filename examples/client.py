"""
Пример клиент во Python (само стандардна библиотека) за REST API на симулаторот.

    python examples/client.py
Претпоставува дека серверот работи (npm start) и апликацијата е отворена во прелистувач.
"""
import json
import time
import urllib.request

BASE = "http://localhost:5173"


def api(method, path, body=None):
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(BASE + path, data=data, method=method,
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=10) as r:
            return json.loads(r.read().decode())
    except urllib.error.HTTPError as e:
        return json.loads(e.read().decode())


print("Здравје:", api("GET", "/api/health")["result"])
fk = api("POST", "/api/fk", {"joints": [0, 20, -45, 0, 30]})["result"]
print("FK -> позиција", fk["position_m"], "m, RPY", fk["rpy_deg"], "°")

ik = api("POST", "/api/ik", {"position": [0.24, -0.08, 0.15], "rpy": [0, 30, -20]})
print("IK ->", json.dumps(ik.get("result") or ik.get("error"), ensure_ascii=False, indent=1)[:600])
time.sleep(3)
print("Состојба:", api("GET", "/api/state").get("result"))
api("POST", "/api/home")
