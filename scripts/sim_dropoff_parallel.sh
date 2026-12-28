#!/bin/bash
# Kilka testow odstawienia platformy naraz, kazdy we wlasnej instancji headless.
#
#   scripts/sim_dropoff_parallel.sh [-n LICZBA] [-m MISJE_NA_INSTANCJE] [-r RTF] [-k KROK_FIZYKI] [-s ODSTEP_S]
#
# Instancje startuja co ODSTEP_S sekund (domyslnie 10), bo start Gazebo + Nav2 jest
# najciezszy. Logi w /tmp/my_bot_par_<data>/<id>/, na koncu podsumowanie.
#
# Domyslnie 4 instancje x 3 misje, rtf 3, krok 4 ms - test 2026-12-28: 11/12 (12. misja ok,
# tylko nie odczytano pozy platformy - poprawione), 195 s na 12 dokowan (~16 s/dokowanie,
# 1 dokowanie w czasie rzeczywistym ~53 s). Bez limitu rtf przy 4 instancjach 2/4 gubily
# taga (16 rdzeni przeciazone), krok 8 ms - dokowanie 6 cm w bok.

N=4; M=3; RTF=3; STEP=0.004; STAGGER=10
while getopts "n:m:r:k:s:" o; do
  case $o in n) N=$OPTARG;; m) M=$OPTARG;; r) RTF=$OPTARG;; k) STEP=$OPTARG;; s) STAGGER=$OPTARG;; *) exit 2;; esac
done
DIR=$(dirname "$(readlink -f "$0")")
BASE=/tmp/my_bot_par_$(date +%Y%m%d_%H%M%S)
mkdir -p "$BASE"
echo "Start $N instancji, rtf $RTF, krok $STEP, logi w $BASE"
T0=$(date +%s)
PIDS=()
for ((i = 0; i < N; i++)); do
  bash "$DIR/sim_dropoff_test.sh" -i "$i" -m "$M" -r "$RTF" -s "$STEP" -o "$BASE/$i" > "$BASE/$i.out" 2>&1 &
  PIDS+=($!)
  (( i < N - 1 )) && sleep "$STAGGER"
done
for p in "${PIDS[@]}"; do wait "$p"; done
echo "--- podsumowanie (calosc $(( $(date +%s) - T0 )) s) ---"
cat "$BASE"/*/wynik.txt 2>/dev/null
OK=$(cat "$BASE"/*/wynik.txt 2>/dev/null | grep -c " OK ")
ALL=$(cat "$BASE"/*/wynik.txt 2>/dev/null | grep -c "^WYNIK")
echo "udane: $OK/$ALL misji (oczekiwane $((N * M)))"
