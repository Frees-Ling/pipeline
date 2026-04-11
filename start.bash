#!/usr/bin/env bash

gnome-terminal -- bash -c "
rostopic pub /heartbeat std_msgs/String "data: '\''alive'\''" -r 10
exec bash
"