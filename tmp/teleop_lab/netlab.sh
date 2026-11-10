#!/usr/bin/env bash
# Two network namespaces (veh, op) joined by a veth pair; each side's egress carries its own netem,
# so uplink (veh -> op) and downlink (op -> veh) are shaped independently.
# Usage: netlab.sh up | down | shape DIR "NETEM ARGS" | run NS CMD...
set -eu
VEH_IP=10.77.0.1
OP_IP=10.77.0.2
dev_of() { case $1 in up) echo "veh veh0" ;; down) echo "op op0" ;; *) exit 2 ;; esac; }
case $1 in
up)
  ip netns add veh
  ip netns add op
  ip link add veh0 netns veh type veth peer name op0 netns op
  ip -n veh addr add $VEH_IP/24 dev veh0
  ip -n op addr add $OP_IP/24 dev op0
  for ns in veh op; do ip -n $ns link set lo up; done
  ip -n veh link set veh0 up
  ip -n op link set op0 up
  # Static neighbours: a stall in a profile would otherwise hold ARP until it times out.
  ip -n veh neigh replace $OP_IP lladdr "$(ip -n op -br link show op0 | awk '{print $3}')" \
    dev veh0 nud permanent
  ip -n op neigh replace $VEH_IP lladdr "$(ip -n veh -br link show veh0 | awk '{print $3}')" \
    dev op0 nud permanent
  # Optional lower TCP minimum RTO (default 200 ms) on both sides, e.g. TCP_RTO_MIN=20ms.
  if [ -n "${TCP_RTO_MIN:-}" ]; then
    ip -n veh route replace 10.77.0.0/24 dev veh0 rto_min "$TCP_RTO_MIN"
    ip -n op route replace 10.77.0.0/24 dev op0 rto_min "$TCP_RTO_MIN"
  fi
  ;;
down)
  ip netns del veh 2>/dev/null || true
  ip netns del op 2>/dev/null || true
  ;;
shape)
  read -r ns dev <<<"$(dev_of "$2")"
  # shellcheck disable=SC2086
  ip netns exec "$ns" tc qdisc replace dev "$dev" root netem $3
  # netem keeps the dequeue timer of the old slot, so held packets would wait for it unless
  # something new is enqueued. TCP enqueues nothing: it holds back retransmits of packets still
  # in a local qdisc. One datagram to the discard port wakes the queue.
  peer=$OP_IP
  [ "$2" = down ] && peer=$VEH_IP
  ip netns exec "$ns" bash -c "echo > /dev/udp/$peer/9"
  ;;
run)
  ns=$2
  shift 2
  exec ip netns exec "$ns" setpriv --reuid="$SUDO_UID" --regid="$SUDO_GID" --init-groups \
    env HOME="/home/$(id -nu "$SUDO_UID")" "$@"
  ;;
esac
