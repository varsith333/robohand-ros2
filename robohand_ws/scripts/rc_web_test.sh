#!/bin/bash
# Exercise the web dashboard API (correct endpoints): state, mode set, cmd gating.
echo "=== GET /api/state ==="
curl -s -m 5 http://localhost:8080/api/state; echo
echo "=== POST cmd while manual (expect 200) ==="
curl -s -m 5 -o /dev/null -w '%{http_code}\n' -X POST http://localhost:8080/api/cmd -H 'Content-Type: application/json' -d '{"x":0.15,"z":0.0}'
echo "=== request auto ==="
curl -s -m 5 -X POST http://localhost:8080/api/mode -H 'Content-Type: application/json' -d '{"mode":"auto"}'; echo
sleep 4
echo "=== GET /api/state (expect mode auto) ==="
curl -s -m 5 http://localhost:8080/api/state; echo
echo "=== POST cmd while auto (expect 409) ==="
curl -s -m 5 -o /dev/null -w '%{http_code}\n' -X POST http://localhost:8080/api/cmd -H 'Content-Type: application/json' -d '{"x":0.15,"z":0.0}'
echo "=== back to manual ==="
curl -s -m 5 -X POST http://localhost:8080/api/mode -H 'Content-Type: application/json' -d '{"mode":"manual"}'; echo
sleep 4
curl -s -m 5 http://localhost:8080/api/state; echo
echo "RC_WEB_TEST_DONE"
