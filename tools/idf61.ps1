param(
    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$IdfArgs
)

$ErrorActionPreference = "Stop"

# Activate ESP-IDF v6.1.1 PowerShell environment
$env:EIM_SKIP_REGISTRY_SYNC = "1"
. "C:\Espressif\tools\Microsoft.v6.1.1.PowerShell_profile.ps1" | Out-Null

# Fix: v6.1.1 profile omits xtensa-esp-elf (installed for esp32s3)
$xtensaBin = "C:\Espressif\tools\xtensa-esp-elf\esp-15.2.0_20251204\xtensa-esp-elf\bin"
$xtensaGdbBin = "C:\Espressif\tools\xtensa-esp-elf-gdb\17.1_20260402\xtensa-esp-elf-gdb\bin"
$env:PATH = "$xtensaBin;$xtensaGdbBin;$env:PATH"

& "C:\Espressif\tools\python\v6.1.1\venv\Scripts\python.exe" "C:\Users\masbc\.espressif\v6.1.1\esp-idf\tools\idf.py" @IdfArgs
exit $LASTEXITCODE
