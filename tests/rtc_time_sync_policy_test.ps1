$mqtt = Get-Content -LiteralPath "Core/Src/AT_MQTT_OS.c" -Raw
$ui = Get-Content -LiteralPath "Core/Src/lv_ui.c" -Raw

if ($mqtt -notmatch "status\s*=\s*MQTT_SendRetCmd\s*\(\s*CMD_SET_TIME_ZONE[\s\S]*status\s*=\s*MQTT_SyncRTCWithNTP\s*\(") {
    Write-Error "MQTT init must synchronize NTP time into the STM32 RTC."
    exit 1
}

if ($mqtt -notmatch "HAL_RTC_SetTime\s*\(" -or
    $mqtt -notmatch "HAL_RTC_SetDate\s*\(") {
    Write-Error "NTP sync must write both RTC time and RTC date."
    exit 1
}

if ($ui -notmatch '\{"Mon", "Tue", "Wed",\s*"Thu", "Fri", "Sat", "Sun"\}') {
    Write-Error "UI weekday labels must match STM32 RTC weekday numbering: Monday=1 ... Sunday=7."
    exit 1
}

Write-Output "rtc time sync policy tests passed"
