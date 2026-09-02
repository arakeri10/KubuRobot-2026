#!/bin/bash

WS_ROOT="$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)"
cp  "$WS_ROOT/launch/launch.log" "$WS_ROOT/launch/previous/log_$(date +%Y-%m-%d_%H-%M-%S).log"