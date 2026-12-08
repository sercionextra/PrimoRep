$OutputEncoding = [System.Text.Encoding]::UTF8
$memTypes = @{ 20="DDR"; 21="DDR2"; 24="DDR3"; 26="DDR4"; 34="DDR5"; 0="Sconosciuto" }

"=========================================="
"      DIAGNOSTICA HARDWARE WINDOWS 10     "
"=========================================="

"`n[1] SISTEMA & SCHEDA MADRE"
$cs = Get-CimInstance Win32_ComputerSystem
$bb = Get-CimInstance Win32_BaseBoard
"Produttore/Modello PC : $($cs.Manufacturer) - $($cs.Model)"
"Scheda Madre          : $($bb.Manufacturer) $($bb.Product)"
"RAM Totale Rilevata   : $([math]::Round($cs.TotalPhysicalMemory / 1GB, 2)) GB"
"Hypervisor gia attivo : $($cs.HypervisorPresent) (se True, la virt. BIOS e attiva)"

"`n[2] CPU & VIRTUALIZZAZIONE"
Get-CimInstance Win32_Processor | ForEach-Object {
    "Modello CPU           : $($_.Name.Trim())"
    "Core Fisici / Thread  : $($_.NumberOfCores) Core / $($_.NumberOfLogicalProcessors) Thread"
    "Frequenza Max         : $($_.MaxClockSpeed) MHz"
    "Virt. BIOS Abilitata  : $($_.VirtualizationFirmwareEnabled)"
    "SLAT / EPT Supportato : $($_.SecondLevelAddressTranslationExtensions)"
}

"`n[3] DETTAGLIO BANCHI RAM"
(Get-CimInstance Win32_PhysicalMemory | Select-Object `
    @{N="Slot";E={$_.DeviceLocator}},
    @{N="Capacita_GB";E={[math]::Round($_.Capacity / 1GB, 2)}},
    @{N="Tipo";E={if($memTypes.ContainsKey([int]$_.SMBIOSMemoryType)){$memTypes[[int]$_.SMBIOSMemoryType]}else{"Altro ($($_.SMBIOSMemoryType))"}}},
    @{N="Velocita_MHz";E={$_.ConfiguredClockSpeed}} | Format-Table -AutoSize | Out-String).TrimEnd()

"`n[4] DISCHI FISICI & PARTIZIONI"
(Get-PhysicalDisk | Select-Object `
    FriendlyName, MediaType, BusType, `
    @{N="Dimensione_GB";E={[math]::Round($_.Size / 1GB, 2)}}, HealthStatus | Format-Table -AutoSize | Out-String).TrimEnd()

(Get-Volume | Where-Object {$_.DriveLetter} | Select-Object `
    DriveLetter, FileSystemLabel, `
    @{N="Totale_GB";E={[math]::Round($_.Size / 1GB, 2)}}, `
    @{N="Libero_GB";E={[math]::Round($_.SizeRemaining / 1GB, 2)}} | Format-Table -AutoSize | Out-String).TrimEnd()

"`n[5] SCHEDE DI RETE"
(Get-NetAdapter | Select-Object Name, InterfaceDescription, Status, LinkSpeed | Format-Table -AutoSize | Out-String).TrimEnd()

"`n[6] VERIFICA RAPIDA HYPER-V / VM (da systeminfo)"
(systeminfo | Select-String -Pattern "Hyper-V" -Context 0,4 | Out-String).TrimEnd()
