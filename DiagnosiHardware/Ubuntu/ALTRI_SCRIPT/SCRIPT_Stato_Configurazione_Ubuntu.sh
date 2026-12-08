echo "===== PACCHETTI ====="
for p in cockpit cockpit-machines qemu-system-x86 libvirt-daemon-system libvirt-clients virtinst; do
  dpkg-query -W -f='${db:Status-Abbrev} ${binary:Package} ${Version}\n' "$p" 2>/dev/null || echo "$p: non installato"
done

echo
echo "===== SERVIZI ====="
for s in cockpit.socket libvirtd.service virtqemud.service; do
  printf "%s: " "$s"
  systemctl is-active "$s" 2>/dev/null || true
done

echo
echo "===== VIRTUALIZZAZIONE ====="
ls -l /dev/kvm
