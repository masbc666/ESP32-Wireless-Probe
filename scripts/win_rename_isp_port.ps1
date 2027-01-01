param(
    [string]$Name = "ESPWirelessProbe ISP",
    [string]$DapName = "ESPWirelessProbe DAP&JTAG",
    [switch]$Check,
    [switch]$Restore,
    [switch]$NoElevate
)

$ErrorActionPreference = "Stop"

foreach ($labelVal in @(@("Name", $Name), @("DapName", $DapName))) {
    if ([string]::IsNullOrWhiteSpace($labelVal[1]) -or ($labelVal[1] -match '["\x00-\x1F]')) {
        Write-Error "Invalid -$($labelVal[0]) value: quotes and control characters are not allowed."
        exit 1
    }
}

$isAdmin = ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole(
    [Security.Principal.WindowsBuiltInRole]::Administrator
)

if (-not $Check -and -not $isAdmin -and -not $NoElevate) {
    $argList = @("-NoProfile", "-ExecutionPolicy", "Bypass", "-NoExit", "-File", "`"$PSCommandPath`"")
    if ($Name -ne "ESPWirelessProbe ISP") { $argList += @("-Name", "`"$Name`"") }
    if ($DapName -ne "ESPWirelessProbe DAP&JTAG") { $argList += @("-DapName", "`"$DapName`"") }
    if ($Restore) { $argList += "-Restore" }
    Write-Host "Requesting Administrator privileges to update FriendlyName..."
    Start-Process -FilePath "powershell.exe" -Verb RunAs -ArgumentList $argList | Out-Null
    exit 0
}

Add-Type -TypeDefinition @"
using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using System.Text;

public static class ProbeSetupApi
{
    public const int SPDRP_DEVICEDESC = 0x00000000;
    public const int SPDRP_FRIENDLYNAME = 0x0000000C;
    public const int ERROR_NO_MORE_ITEMS = 259;

    [StructLayout(LayoutKind.Sequential)]
    public struct SP_DEVINFO_DATA
    {
        public uint cbSize;
        public Guid ClassGuid;
        public uint DevInst;
        public IntPtr Reserved;
    }

    [DllImport("setupapi.dll", CharSet = CharSet.Unicode, SetLastError = true)]
    public static extern IntPtr SetupDiGetClassDevsW(
        ref Guid ClassGuid,
        string Enumerator,
        IntPtr hwndParent,
        uint Flags
    );

    [DllImport("setupapi.dll", SetLastError = true)]
    public static extern bool SetupDiEnumDeviceInfo(
        IntPtr DeviceInfoSet,
        uint MemberIndex,
        ref SP_DEVINFO_DATA DeviceInfoData
    );

    [DllImport("setupapi.dll", CharSet = CharSet.Unicode, SetLastError = true)]
    public static extern bool SetupDiGetDeviceInstanceIdW(
        IntPtr DeviceInfoSet,
        ref SP_DEVINFO_DATA DeviceInfoData,
        StringBuilder DeviceInstanceId,
        uint DeviceInstanceIdSize,
        out uint RequiredSize
    );

    [DllImport("setupapi.dll", CharSet = CharSet.Unicode, SetLastError = true)]
    public static extern bool SetupDiGetDeviceRegistryPropertyW(
        IntPtr DeviceInfoSet,
        ref SP_DEVINFO_DATA DeviceInfoData,
        uint Property,
        out uint PropertyRegDataType,
        byte[] PropertyBuffer,
        uint PropertyBufferSize,
        out uint RequiredSize
    );

    [DllImport("setupapi.dll", CharSet = CharSet.Unicode, SetLastError = true)]
    public static extern bool SetupDiSetDeviceRegistryPropertyW(
        IntPtr DeviceInfoSet,
        ref SP_DEVINFO_DATA DeviceInfoData,
        uint Property,
        byte[] PropertyBuffer,
        uint PropertyBufferSize
    );

    [DllImport("setupapi.dll", SetLastError = true)]
    public static extern bool SetupDiDestroyDeviceInfoList(IntPtr DeviceInfoSet);

    public class DeviceEntry
    {
        public string InstanceId;
        public string CurrentFriendlyName;
        public string DeviceDesc;
    }

    public static List<DeviceEntry> EnumUsbDevices(Guid classGuid, string prefix)
    {
        var result = new List<DeviceEntry>();
        IntPtr set = SetupDiGetClassDevsW(ref classGuid, "USB", IntPtr.Zero, 0);
        if (set == new IntPtr(-1))
        {
            throw new System.ComponentModel.Win32Exception(Marshal.GetLastWin32Error());
        }
        try
        {
            uint idx = 0;
            while (true)
            {
                var data = new SP_DEVINFO_DATA();
                data.cbSize = (uint)Marshal.SizeOf(typeof(SP_DEVINFO_DATA));
                if (!SetupDiEnumDeviceInfo(set, idx++, ref data))
                {
                    int err = Marshal.GetLastWin32Error();
                    if (err == ERROR_NO_MORE_ITEMS) break;
                    throw new System.ComponentModel.Win32Exception(err);
                }
                var sb = new StringBuilder(512);
                uint req;
                if (!SetupDiGetDeviceInstanceIdW(set, ref data, sb, (uint)sb.Capacity, out req))
                {
                    continue;
                }
                string inst = sb.ToString();
                if (!inst.StartsWith(prefix, StringComparison.OrdinalIgnoreCase))
                {
                    continue;
                }
                string friendly = "";
                uint regType;
                byte[] buf = new byte[512];
                if (SetupDiGetDeviceRegistryPropertyW(set, ref data, (uint)SPDRP_FRIENDLYNAME, out regType, buf, (uint)buf.Length, out req) && req >= 2)
                {
                    friendly = Encoding.Unicode.GetString(buf, 0, (int)req).TrimEnd('\0');
                }
                string devDesc = "";
                if (SetupDiGetDeviceRegistryPropertyW(set, ref data, (uint)SPDRP_DEVICEDESC, out regType, buf, (uint)buf.Length, out req) && req >= 2)
                {
                    devDesc = Encoding.Unicode.GetString(buf, 0, (int)req).TrimEnd('\0');
                }
                result.Add(new DeviceEntry { InstanceId = inst, CurrentFriendlyName = friendly, DeviceDesc = devDesc });
            }
        }
        finally
        {
            SetupDiDestroyDeviceInfoList(set);
        }
        return result;
    }

    public static void SetFriendlyName(Guid classGuid, string instanceId, string newFriendlyName)
    {
        IntPtr set = SetupDiGetClassDevsW(ref classGuid, "USB", IntPtr.Zero, 0);
        if (set == new IntPtr(-1))
        {
            throw new System.ComponentModel.Win32Exception(Marshal.GetLastWin32Error());
        }
        try
        {
            uint idx = 0;
            while (true)
            {
                var data = new SP_DEVINFO_DATA();
                data.cbSize = (uint)Marshal.SizeOf(typeof(SP_DEVINFO_DATA));
                if (!SetupDiEnumDeviceInfo(set, idx++, ref data))
                {
                    int err = Marshal.GetLastWin32Error();
                    if (err == ERROR_NO_MORE_ITEMS) break;
                    throw new System.ComponentModel.Win32Exception(err);
                }
                var sb = new StringBuilder(512);
                uint req;
                if (!SetupDiGetDeviceInstanceIdW(set, ref data, sb, (uint)sb.Capacity, out req))
                {
                    continue;
                }
                if (!sb.ToString().Equals(instanceId, StringComparison.OrdinalIgnoreCase))
                {
                    continue;
                }
                byte[] bytes = Encoding.Unicode.GetBytes(newFriendlyName + "\0");
                if (!SetupDiSetDeviceRegistryPropertyW(set, ref data, (uint)SPDRP_FRIENDLYNAME, bytes, (uint)bytes.Length))
                {
                    throw new System.ComponentModel.Win32Exception(Marshal.GetLastWin32Error());
                }
                return;
            }
            throw new InvalidOperationException("Device instance not found: " + instanceId);
        }
        finally
        {
            SetupDiDestroyDeviceInfoList(set);
        }
    }
}
"@

$foundAny = $false

# 1. USB ISP COM port (CDC-ACM, VID_303A&PID_8301)
$portsGuid = [Guid]"4D36E978-E325-11CE-BFC1-08002BE10318"
$ispPrefix = "USB\VID_303A&PID_8301"
$ispPorts = [ProbeSetupApi]::EnumUsbDevices($portsGuid, $ispPrefix)

foreach ($p in $ispPorts) {
    $regPath = "HKLM:\SYSTEM\CurrentControlSet\Enum\$($p.InstanceId)\Device Parameters"
    $portName = (Get-ItemProperty -Path $regPath -Name "PortName" -ErrorAction SilentlyContinue).PortName
    if ([string]::IsNullOrWhiteSpace($portName)) {
        Write-Warning "Skipping $($p.InstanceId): PortName not found."
        continue
    }
    $foundAny = $true
    $baseDesc = if (-not [string]::IsNullOrWhiteSpace($p.DeviceDesc)) { $p.DeviceDesc } else { "USB Serial Device" }
    $targetFriendly = if ($Restore) { "$baseDesc ($portName)" } else { "$Name ($portName)" }
    Write-Host "[ISP] Found: $($p.InstanceId)"
    Write-Host "  Port:    $portName"
    Write-Host "  Current: $($p.CurrentFriendlyName)"
    Write-Host "  Target:  $targetFriendly"

    if ($Check) {
        continue
    }
    if (-not $isAdmin) {
        throw "Administrator privileges are required to update FriendlyName."
    }
    [ProbeSetupApi]::SetFriendlyName($portsGuid, $p.InstanceId, $targetFriendly)
    Write-Host "  Status:  UPDATED" -ForegroundColor Green
}

# 2. DAP&JTAG WinUSB device (VID_0D28&PID_0204, strictly filtered by USB descriptor)
$winUsbGuid = [Guid]"88BAE032-5A81-49F0-BC3D-A4FF138216D6"
$dapPrefix = "USB\VID_0D28&PID_0204"
$allowedBusDescs = @("ESPWirelessProbe CMSIS-DAP & JTAG", "ESPWirelessProbe DAP&JTAG", "ESP32S3 Wireless DAP")
$dapDevices = [ProbeSetupApi]::EnumUsbDevices($winUsbGuid, $dapPrefix)

foreach ($d in $dapDevices) {
    $busDesc = (Get-PnpDeviceProperty -InstanceId $d.InstanceId -KeyName "DEVPKEY_Device_BusReportedDeviceDesc" -ErrorAction SilentlyContinue).Data
    if ([string]::IsNullOrWhiteSpace($busDesc) -or ($allowedBusDescs -notcontains $busDesc)) {
        continue
    }
    $foundAny = $true
    $targetFriendly = if ($Restore) { $busDesc } else { $DapName }
    Write-Host "[DAP] Found: $($d.InstanceId)"
    Write-Host "  BusDesc: $busDesc"
    Write-Host "  Current: $($d.CurrentFriendlyName)"
    Write-Host "  Target:  $targetFriendly"

    if ($Check) {
        continue
    }
    if (-not $isAdmin) {
        throw "Administrator privileges are required to update FriendlyName."
    }
    [ProbeSetupApi]::SetFriendlyName($winUsbGuid, $d.InstanceId, $targetFriendly)
    Write-Host "  Status:  UPDATED" -ForegroundColor Green
}

if (-not $foundAny) {
    Write-Warning "No matching ESPWirelessProbe ISP ($ispPrefix) or DAP&JTAG ($dapPrefix) device found. Please plug in the probe in USB ISP / DAP&JTAG mode once, then run this script again."
    exit 1
}

if ($Check) {
    Write-Host "`n[Check mode] No registry changes were made."
} else {
    Write-Host "`nDone. Replug or refresh Device Manager to confirm the updated names."
}
