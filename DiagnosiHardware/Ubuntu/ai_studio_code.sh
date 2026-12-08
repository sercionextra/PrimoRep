#!/bin/bash

echo "=========================================="
echo "       DIAGNOSTICA HARDWARE UBUNTU        "
echo "=========================================="

echo -e "\n[1] SISTEMA & SCHEDA MADRE"
echo "OS / Kernel     : $(grep PRETTY_NAME /etc/os-release | cut -d'"' -f2) ($(uname -r))"
if [ -d /sys/firmware/efi ]; then
    echo "Modalità Boot   : UEFI"
else
    echo "Modalità Boot   : Legacy BIOS"
fi

if [ "$EUID" -eq 0 ] && command -v dmidecode &>/dev/null; then
    MB_MAN=$(dmidecode -s baseboard-manufacturer 2>/dev/null)
    MB_PROD=$(dmidecode -s baseboard-product-name 2>/dev/null)
    SYS_PROD=$(dmidecode -s system-product-name 2>/dev/null)
    echo "Sistema/Modello : $SYS_PROD"
    echo "Scheda Madre    : $MB_MAN $MB_PROD"
else
    echo "Scheda Madre    : (Esegui con 'sudo' per leggere questi dettagli)"
fi

echo -e "\n[2] CPU & VIRTUALIZZAZIONE"
lscpu | grep -E "Model name|Architecture|CPU\(s\)|Thread\(s\) per core|Core\(s\) per socket|CPU max MHz|CPU MHz|Virtualization"
VIRT_CORES=$(grep -E -c '(vmx|svm)' /proc/cpuinfo)
echo "Flag VM (vmx/svm) : Rilevati su $VIRT_CORES thread logici"
if [ -e /dev/kvm ]; then
    echo "Accelerazione KVM : ATTIVA (/dev/kvm disponibile)"
else
    echo "Accelerazione KVM : NON attiva (controlla se abilitata nel BIOS o carica modulo kvm)"
fi

echo -e "\n[3] RAM & BANCHI INSTALLATI"
free -h
if [ "$EUID" -eq 0 ] && command -v dmidecode &>/dev/null; then
    echo "--- Dettaglio Slot RAM ---"
    dmidecode -t 17 | grep -E "^\s*(Locator|Size|Type|Speed|Configured Memory Speed):" | grep -v "Type Detail"
fi

echo -e "\n[4] DISCHI FISICI & SPAZIO DISPONIBILE"
echo "(Nota: ROTA = 0 significa SSD/NVMe, ROTA = 1 significa HDD meccanico)"
lsblk -d -o NAME,MODEL,SIZE,ROTA,TRAN
echo "--- Spazio Partizioni ---"
df -h -x tmpfs -x devtmpfs -x squashfs

echo -e "\n[5] SCHEDE DI RETE & VELOCITÀ LINK"
ip -br addr
echo "--- Velocità Interfacce Fisiche ---"
for iface in /sys/class/net/*; do
    name=$(basename "$iface")
    [ "$name" = "lo" ] && continue
    state=$(cat "$iface/operstate" 2>/dev/null)
    speed=$(cat "$iface/speed" 2>/dev/null)
    [ -z "$speed" ] && speed="N/A (Wi-Fi o cavo scollegato)" || speed="${speed} Mbps"
    echo "$name -> Stato: $state | Velocità: $speed"
done
echo "--- Controller di Rete PCI ---"
lspci | grep -i -E "ethernet|network|wireless"
