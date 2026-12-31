#!/bin/bash
# Deploy lekiwi-pi-aarch64.tar.gz to Raspberry Pi and bootstrap SSH key auth.
# Usage: PI_USER=<user> PI_PASS=<password> ./deploy_to_pi.sh [PI_IP]
set -euo pipefail

ROOT_DIR=$(cd "$(dirname "$0")/.." && pwd)
PKG="$ROOT_DIR/build-pi/lekiwi-pi-aarch64.tar.gz"
export TARGET_HOST="${1:-192.168.1.8}"
export PI_USER="${PI_USER:?请设置 PI_USER 环境变量（树莓派 SSH 用户名）}"
export PI_PASS="${PI_PASS:?请设置 PI_PASS 环境变量（树莓派 SSH 密码）}"
export PUBKEY_FILE="${PUBKEY_FILE:-$HOME/.ssh/id_rsa.pub}"

if [ ! -f "$PKG" ]; then
  echo "Package missing: $PKG (run tools/build_pi.sh first)" >&2
  exit 1
fi

export PKG
expect <<'EOF'
set timeout 300
set pw $env(PI_PASS)
set dest "$env(PI_USER)@$env(TARGET_HOST)"

puts "\[deploy\] scp package to $dest ..."
spawn scp -o StrictHostKeyChecking=accept-new -o PreferredAuthentications=password -o PubkeyAuthentication=no $env(PKG) ${dest}:/tmp/lekiwi-pi-aarch64.tar.gz
expect {
  -re "(?i)password:" { send -- "$pw\r"; exp_continue }
  eof
}
catch wait result
if {[lindex $result 3] != 0} { puts stderr "scp failed"; exit 1 }

if {[file exists $env(PUBKEY_FILE)]} {
  set fp [open $env(PUBKEY_FILE) r]
  set pub [string trim [read $fp]]
  close $fp
  set remote "mkdir -p ~/.ssh && chmod 700 ~/.ssh && echo '$pub' >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys"
  spawn ssh -o StrictHostKeyChecking=accept-new -o PreferredAuthentications=password -o PubkeyAuthentication=no $dest $remote
  expect {
    -re "(?i)password:" { send -- "$pw\r"; exp_continue }
    eof
  }
}

puts "\[deploy\] extracting and running install.sh via sudo ..."
spawn ssh -tt -o StrictHostKeyChecking=accept-new $dest {rm -rf /tmp/lekiwi-pkg && mkdir -p /tmp/lekiwi-pkg && tar xzf /tmp/lekiwi-pi-aarch64.tar.gz -C /tmp/lekiwi-pkg && sudo -S sh /tmp/lekiwi-pkg/install.sh}
expect {
  -re "(?i)password" { send -- "$pw\r"; exp_continue }
  eof
}
catch wait result
if {[lindex $result 3] != 0} { puts stderr "remote install failed"; exit 1 }
puts "\[deploy\] install finished."
EOF
