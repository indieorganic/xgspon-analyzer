#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
mode="${1:---all}"
set --
source /home/harry/xc2307.env
set -u

case "$mode" in
  --assertions)
    export XGSPON_XMSIM_OPTS="+XGSPON_ASSERTIONS"
    ;;
  --coverage)
    export XGSPON_XMELAB_OPTS="-coverage functional"
    export XGSPON_XMSIM_OPTS="-covoverwrite +XGSPON_COVERAGE"
    ;;
  --all)
    export XGSPON_XMELAB_OPTS="-coverage functional"
    export XGSPON_XMSIM_OPTS="-covoverwrite +XGSPON_ASSERTIONS +XGSPON_COVERAGE"
    ;;
  *)
    echo "usage: $0 [--assertions|--coverage|--all]" >&2
    exit 2
    ;;
esac

./tb_xgspon_analyzer.sh
