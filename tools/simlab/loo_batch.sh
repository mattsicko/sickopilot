#!/bin/bash
# usage: loo_batch.sh <route> [<route> ...]  -> leave-one-out memory + back-road sim per drive, all in parallel
cd /opt/sp
one() {
  r=$1; id=${r:6:2}
  PYTHONPATH=. /opt/venv312/bin/python /opt/scripts/bendmem_build.py --exclude ${r%%--*} --out /data/mem_wo_$id >/dev/null 2>&1
  BENDMEM_DB=/data/mem_wo_$id/bendmem.sqlite /opt/scripts/run_sim.sh sim_map.py $r > /data/out/memtest_$id.txt 2>&1
  echo "== $id: $(grep -E '^curves' /data/out/memtest_$id.txt) | $(grep SUMMARY /data/out/memtest_$id.txt | cut -c9-) | recorded $(grep -o '~recorded [0-9]*%' /data/out/memtest_$id.txt)"
}
export -f one
printf '%s\n' "$@" | xargs -P 16 -I{} bash -c 'one {}'
