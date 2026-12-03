#!/bin/sh
# Build and run the prototype SIL bench. Results go to results/.
set -e
cd "$(dirname "$0")"
mkdir -p results
gcc -std=gnu99 -O2 -Istubs proto_sil.c -lm -o proto_sil
./proto_sil 300 > results/raw.txt
grep -v '^TRIP' results/raw.txt > results/checks.txt
{ echo "run,trip_ms,dc1_fault,dc2_dropped,alarm"; grep '^TRIP' results/raw.txt | awk '{print $2","$3","$4","$5","$6}'; } > results/trip_ms.csv
awk -F, 'NR>1{n++; s+=$2; if(min==""||$2<min)min=$2; if($2>max)max=$2; if($3==1)f++; if($4==1)d++}
  END{printf "DC1 trip at 1.25 A (limit 0.80 A), %d random short instants: min %.1f / mean %.1f / max %.1f ms; latched %d/%d; DC2 dropped %d\n", n, min, s/n, max, f, n, d}' results/trip_ms.csv >> results/checks.txt
rm -f results/raw.txt proto_sil
cat results/checks.txt
