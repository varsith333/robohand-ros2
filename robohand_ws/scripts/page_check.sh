#!/bin/bash
curl -s -m 5 http://localhost:8080/ > /tmp/page.html
grep -oE 'PARK UP|RAISE UP|ABOVE BOX|ONTO BOX|OVER DECK|ON DECK' /tmp/page.html
echo "--- tooltips ---"
grep -oE 'title="[^"]*"' /tmp/page.html
