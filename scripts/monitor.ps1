<#
.SYNOPSIS
  Open the ESP32 serial console (logs + `diffbot>` prompt). Ctrl+] to exit.
.EXAMPLE
  ./scripts/monitor.ps1 -Port COM5
#>
param([string]$Port = "COM5")
# DTR/RTS low so opening the port does not hold the chip in reset / boot mode.
python -m serial.tools.miniterm --raw --eol CRLF --dtr 0 --rts 0 $Port 115200
