#!/usr/bin/env bash
# Host-side dispatcher for RViz panel requests. The existing wrapper owns all
# lifecycle and safety checks; this process only forwards allowlisted actions.
set -Eeuo pipefail

ENTRYPOINT="${1:?interactive_demo.sh path required}"
LOG_DIR="${2:?session log directory required}"
AW_CONTAINER="${3:?Autoware container required}"
REQUEST="$LOG_DIR/ui-command.request"
STATUS="$LOG_DIR/ui-command.status"
OUTPUT="$LOG_DIR/ui-command-last.log"

write_status() {
  local temporary="$STATUS.tmp.$$"
  printf '%s\n' "$1" >"$temporary"
  mv -f "$temporary" "$STATUS"
}

write_status "READY — 2D Pose Estimate applies Start automatically; select Goal, then press Drive"
while [[ "$(docker inspect -f '{{.State.Running}}' "$AW_CONTAINER" 2>/dev/null || true)" == true ]]; do
  if [[ -f "$REQUEST" ]]; then
    command="$(<"$REQUEST")"
    rm -f "$REQUEST"
    weather_ticket="" weather_event=""
    if [[ "$command" =~ ^drive-passenger-weather\ ([0-9]+)\ ([a-f0-9]{12})$ ]]; then
      weather_ticket="${BASH_REMATCH[1]}" weather_event="${BASH_REMATCH[2]}"
      command=drive
    fi
    case "$command" in
      apply|drive|hold|stop|status|spawn_pedestrian|remove_pedestrians|remove_actors) ;;
      *) write_status "REJECTED — unknown command"; continue ;;
    esac
    write_status "RUNNING $command"
    INTERACTIVE_PRESET_WEATHER_TICKET="$weather_ticket" INTERACTIVE_PRESET_WEATHER_EVENT="$weather_event" \
      setsid "$ENTRYPOINT" "$command" >"$OUTPUT" 2>&1 &
    action_pid=$!
    interrupted=0
    while true; do
      process_state="$(ps -o stat= -p "$action_pid" 2>/dev/null | tr -d ' ' || true)"
      [[ -n "$process_state" && "$process_state" != Z* ]] || break
      if [[ -f "$REQUEST" ]]; then
        next_command="$(<"$REQUEST")"
        if [[ ( "$next_command" == stop || "$next_command" == hold ) && "$command" == drive ]]; then
          rm -f "$REQUEST"
          write_status "RUNNING $next_command — requesting coordinated STOP"
          set +e
          "$ENTRYPOINT" "$next_command" >>"$OUTPUT" 2>&1
          stop_result=$?
          kill -TERM -- "-$action_pid" 2>/dev/null || true
          wait "$action_pid" 2>/dev/null || true
          set -e
          { printf '\nCommand: drive interrupted by %s; exit: %s\n' "$next_command" "$stop_result"; cat "$OUTPUT"; } >>"$LOG_DIR/ui-command-history.log"
          write_status "DONE $next_command — exit $stop_result"
          interrupted=1
          [[ "$next_command" != hold ]] || interrupted=2
          break
        elif [[ "$command" == drive && "$next_command" =~ ^(spawn_pedestrian|remove_pedestrians|remove_actors)$ ]]; then
          # Test actors may change during a drive; the car reacts by itself.
          rm -f "$REQUEST"
          "$ENTRYPOINT" "$next_command" >>"$OUTPUT" 2>&1 || true
          write_status "RUNNING drive"
        elif [[ ( "$next_command" != stop && "$next_command" != hold ) || "$command" == stop || "$command" == hold ]]; then
          rm -f "$REQUEST"
          write_status "REJECTED — $command is still running; only STOP is accepted now"
        fi
      fi
      sleep 0.25
    done
    if (( interrupted )); then
      if (( interrupted == 2 )); then continue; fi
      break
    fi
    set +e
    wait "$action_pid"
    result=$?
    set -e
    { printf '\nCommand: %s; exit: %s\n' "$command" "$result"; cat "$OUTPUT"; } >>"$LOG_DIR/ui-command-history.log"
    if [[ "$command" == stop ]]; then
      write_status "DONE stop — session ended (exit $result)"
      break
    fi
    if (( result == 0 )); then
      write_status "DONE $command — PASS; see interactive logs for details"
    else
      write_status "DONE $command — FAILED; see interactive logs for details"
    fi
  fi
  sleep 0.25
done
