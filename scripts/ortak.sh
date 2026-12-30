# Diğer betikler tarafından "source" edilir.
KOK="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ARDUPILOT_SURUM=4.7.2
# ArduPlane ikilisini bul: önce ARDUPLANE değişkeni, sonra kendi derlemeniz, sonra indirilen
arduplane_bul() {
  local a
  for a in "${ARDUPLANE:-}" "$HOME/ardupilot_ws/ardupilot/build/sitl/bin/arduplane" \
           "$HOME/ardupilot/build/sitl/bin/arduplane" "$KOK/.indirilen/arduplane"; do
    [ -n "$a" ] && [ -x "$a" ] && { echo "$a"; return 0; }
  done
  return 1
}
