#!/bin/bash
# Usage:
#   genappcfg.sh mapfile appname dstcfg
#

if [ $# -ne 3 ]; then
  echo "illegal number of parameters"
  exit -1
fi

MAP_FILE="$1"
APP_NAME="$2"
SASOSCFG_FILE="$3"

IS_WATCHONE_SLT=0

if [[ "$1" == *"watchone_slt"* ]];
then
    IS_WATCHONE_SLT=1
fi

MAP_CONTENT="$(cat $MAP_FILE)"

RAM_START="$(echo "$MAP_CONTENT" | grep " RAM_BASE = " | awk '{ print $1 }')"
RAM_SIZE="$(echo "$MAP_CONTENT" | grep " RAM_SIZE = " | awk '{ print $1 }')"
RAM_END="$(printf "0x%08x\n" $(($RAM_START + $RAM_SIZE)))"

ALGO_RAM_BASE="$(echo "$MAP_CONTENT" | grep " _end_mem = " | awk '{ print $1 }')"
ALGO_ROM_BASE="$(echo "$MAP_CONTENT" | grep " _end_fw = " | awk '{ print $1 }')"

SASOS_MEM="$(echo "$MAP_CONTENT" | grep "^\." \
  | awk -v RAM_START=$RAM_START -v RAM_END=$RAM_END '$2 >= RAM_START && $2 < RAM_END { print }' \
  | sort -k 2,2 -r -b \
  | awk '
      NR == 1 { addr = $2; next }
      strtonum($3) != 0 {
        size = strtonum(addr) - strtonum($2)
        if (size != 0) {
          printf "%s\t%s\t0x%08x\n", $1, $2, size
        }
        addr = $2
      }
    ' \
  | sort -k 2,2 -b)"
SASOS_MEM_SIZE="$(echo "${SASOS_MEM}" \
  | awk '{ sum += strtonum($3) } END { printf "0x%08x", sum }')"
SASOS_MEM="$(echo "${SASOS_MEM}" \
  | awk '
      BEGIN { printf "%4s\"sections\": ", OFS }
      NR == 1 { sep = "[" }
      NR != 1 { sep = "," }
      {
        printf "%c\n%6s{\n%8s\"name\": \"%s\",\n%8s\"size\": \"%s\"\n%6s}",
          sep, OFS, OFS, $1, OFS, $3, OFS
      }
      END { printf "\n%4s]\n", OFS }
    ')"
SASOS_MEM="$(echo "${SASOS_MEM@Q}" | sed -e "s/^\$'//" -e "s/'$//")"

if [ "$IS_WATCHONE_SLT" -eq 1 ]; then
# Watchone SLT不需要启动Sensorhub App，默认将sensorhub_base置位0xFFFFFFFF，
# Sasos检测到为0xFFFFFFFF，就不会启动Sensorhub App
SASOS_BASE=0xffffffff
else
SASOS_BASE="$(echo "$MAP_CONTENT" | grep " _start$" | awk '{ print $1 }')"
fi

cat << @@EOF > $SASOSCFG_FILE
{
  "memory": {
    "name": "${APP_NAME}",
    "size": 0
  },
  "values": {
    "${APP_NAME}_base": "${SASOS_BASE}",
    "libsensoralg_ram_base": "${ALGO_RAM_BASE}",
    "libsensoralg_rom_base": "${ALGO_ROM_BASE}"
  }
}
@@EOF

sed -i "/\"${APP_NAME}\"/!b;n;s/:.*/: \"$SASOS_MEM_SIZE\",/" $SASOSCFG_FILE
sed -i "/\"${APP_NAME}\"/!b;n;a\\$SASOS_MEM" $SASOSCFG_FILE
sed -i "/\"${APP_NAME}\"/!b;n;i\\    \"start\": \"$RAM_START\"," $SASOSCFG_FILE
