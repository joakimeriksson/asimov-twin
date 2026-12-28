# The live page's gamepad, on the Microduck itself (viz/demo/live.py). scripts/duck-live.txt types
# this file into the duck's console (its debug shell) and runs it there with bash, on that console.
# It reads the lines the world sends on the console and sends Pollen's UDP pad packets to netpadd
# on the board (127.0.0.1:4210), 20 a second, as a gamepad on the network would
# (ducksim.board.NetPad: "DKPD", version 1, seq, t_ms, six axes, the buttons; 28 bytes).
#
#   P LX LY RX RY   the sticks, -32767..32767 (left: turn and walk, right: look)
#   T MASK          tap buttons (pad-map's bits): pressed for 5 packets
#   Q               quack (the right trigger, for 8 packets)
#   C COMMAND       run COMMAND in the background (its output comes out on the console)
#
# t_ms is 0: netpadd then skips its lateness check, which compares the sender's clock to its own.
# No packet byte is 10 (a newline): bash's printf might flush a line-buffered stdout there and
# split the datagram (a seq with one is skipped, an axis is nudged by 1).
exec 3>/dev/udp/127.0.0.1/4210 || { echo "PAD_FAILED: no /dev/udp in this bash"; exit 1; }
stty -echo 2>/dev/null
lx=0 ly=0 rx=0 ry=0 tap=0 tapn=0 rtn=0
s=$(( (RANDOM << 15 | RANDOM) & 0xffff0000 ))
has_nl() { (( ($1 & 255) == 10 || ($1 >> 8 & 255) == 10 || ($1 >> 16 & 255) == 10 || ($1 >> 24 & 255) == 10 )); }
b16() { local v=$(( $2 & 65535 )); (( (v & 255) == 10 )) && v=$(( v ^ 1 )); (( (v >> 8) == 10 )) && v=$(( v ^ 256 )); printf -v "$1" '\\x%02x\\x%02x' $(( v & 255 )) $(( v >> 8 )); }
echo PAD_READY
while :; do
    if IFS= read -r -t 0.05 l; then
        case $l in
            P\ *) set -- $l; lx=$2 ly=$3 rx=$4 ry=$5 ;;
            T\ *) tap=${l#T }; tapn=5 ;;
            Q) rtn=8 ;;
            C\ *) ( eval "${l#C }" ) & ;;
        esac
    fi
    s=$(( (s + 1) & 0xffffffff )); while has_nl $s; do s=$(( (s + 1) & 0xffffffff )); done
    b=0; if (( tapn > 0 )); then b=$tap; tapn=$(( tapn - 1 )); fi
    r=0; if (( rtn > 0 )); then r=32767; rtn=$(( rtn - 1 )); fi
    b16 S0 $s; b16 S1 $(( s >> 16 ))
    b16 A0 $lx; b16 A1 $ly; b16 A2 $rx; b16 A3 $ry; b16 A5 $r; b16 BT $b
    printf "DKPD\\x01\\x00$S0$S1\\x00\\x00\\x00\\x00$A0$A1$A2$A3\\x00\\x00$A5$BT" >&3
done
