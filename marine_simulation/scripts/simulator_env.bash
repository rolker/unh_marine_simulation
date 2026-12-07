# Join the ben sim from another shell: source this file, do not run it.
#
#   source "$(ros2 pkg prefix marine_simulation)/lib/marine_simulation/simulator_env.bash"
#
# The ben sim started by simulator.bash runs on rmw_cyclonedds_cpp, on
# this machine's loopback interface only: join it from this machine. A
# shell that starts CAMP, the ros2 CLI or rviz separately must use the same
# RMW and the same ROS_DOMAIN_ID as the sim; a shell left on Fast DDS sees
# nothing. This file:
#   - exports RMW_IMPLEMENTATION=rmw_cyclonedds_cpp, naming an inherited
#     other RMW it replaces;
#   - exports the sim's CYCLONEDDS_URI (loopback only, as the sim is local
#     to this machine; ParticipantIndex none, so this shell's processes are
#     not refused past the 32-participant cap of the configuration
#     rmw_cyclonedds_cpp generates), replacing an inherited one and naming
#     it, as simulator.bash does;
#   - exports ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET and unsets
#     ROS_STATIC_PEERS, naming each inherited value it replaces or drops, as
#     simulator.bash does (its header says why: rmw_cyclonedds_cpp applies
#     them before the URI, and OFF or LOCALHOST break discovery with it);
#   - stops the ros2 daemon, so a daemon started under another RMW does not
#     answer `ros2 node list` and friends.
# Nothing is added to ~/.bashrc: each shell opts in.
# A stopgap, as simulator.bash is: its header says why and when it goes.

if ! (return 0 2>/dev/null); then
  echo "simulator_env.bash: source this file, do not run it:" >&2
  echo "  source \"$0\"" >&2
  exit 1
fi

if [ -n "${RMW_IMPLEMENTATION:-}" ] && [ "$RMW_IMPLEMENTATION" != rmw_cyclonedds_cpp ]; then
  echo "simulator_env: replacing inherited RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION" >&2
fi
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
# Keep in step with simulator.bash.
__simulator_uri='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo" multicast="true"/></Interfaces></General><Discovery><ParticipantIndex>none</ParticipantIndex></Discovery></Domain></CycloneDDS>'
if [ -n "${CYCLONEDDS_URI+x}" ] && [ "$CYCLONEDDS_URI" != "$__simulator_uri" ]; then
  echo "simulator_env: replacing inherited CYCLONEDDS_URI=$CYCLONEDDS_URI" >&2
fi
export CYCLONEDDS_URI="$__simulator_uri"
unset __simulator_uri
# Keep in step with simulator.bash.
if [ -n "${ROS_AUTOMATIC_DISCOVERY_RANGE:-}" ] && [ "$ROS_AUTOMATIC_DISCOVERY_RANGE" != SUBNET ]; then
  echo "simulator_env: replacing inherited ROS_AUTOMATIC_DISCOVERY_RANGE=$ROS_AUTOMATIC_DISCOVERY_RANGE" >&2
fi
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
if [ -n "${ROS_STATIC_PEERS:-}" ]; then
  echo "simulator_env: unsetting inherited ROS_STATIC_PEERS=$ROS_STATIC_PEERS" >&2
fi
unset ROS_STATIC_PEERS
ros2 daemon stop >/dev/null 2>&1 || true
echo "simulator_env: RMW_IMPLEMENTATION=rmw_cyclonedds_cpp, ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0 (unset)}"
