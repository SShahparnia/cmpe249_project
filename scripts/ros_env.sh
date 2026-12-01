# Shared ROS 2 environment for the laptop AND the Jetson (Module 3, step 5).
# Source it from ~/.bashrc:   source <repo>/scripts/ros_env.sh
# Both machines must agree on ROS_DOMAIN_ID and RMW_IMPLEMENTATION.

_EB_REPO="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")/.." && pwd)"

source /opt/ros/humble/setup.bash
[ -f "$_EB_REPO/install/setup.bash" ] && source "$_EB_REPO/install/setup.bash"

export ROS_DOMAIN_ID=49                       # team-wide; change here only
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp  # roadmap-explorer also recommends CycloneDDS

# Pin DDS to the laptop<->Jetson Ethernet link when EB_IFACE is set
# (e.g. export EB_IFACE=enp3s0 before sourcing). Unset = CycloneDDS picks.
# EB_PEERS (optional, space-separated IPs of BOTH machines on that link): unicast discovery
# instead of multicast, for links where multicast does not pass (WSL2 mirrored networking to
# the Jetson's USB-C link: EB_IFACE=eth2 EB_PEERS="192.168.55.100 192.168.55.1" on WSL,
# EB_IFACE=l4tbr0 with the same EB_PEERS on the Jetson). Unset = multicast, as before.
if [ -n "${EB_IFACE:-}" ]; then
  if [ -n "${EB_PEERS:-}" ]; then
    _eb_peers=""
    for _p in $EB_PEERS; do _eb_peers="$_eb_peers<Peer address=\"$_p\"/>"; done
    export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$EB_IFACE\" multicast=\"false\"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex><Peers>$_eb_peers</Peers></Discovery></Domain></CycloneDDS>"
    unset _eb_peers _p
  else
    export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$EB_IFACE\"/></Interfaces></General></Domain></CycloneDDS>"
  fi
fi

export EB_REPO="$_EB_REPO"
unset _EB_REPO
