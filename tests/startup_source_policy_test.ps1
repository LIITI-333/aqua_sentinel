$freertos = Get-Content -LiteralPath "Core/Src/freertos.c" -Raw

if ($freertos -match "Aeration pump ON \(startup\)" -or
    $freertos -match "上电默认先开启增氧泵") {
    Write-Error "Auto control task must not force the aeration pump on during boot."
    exit 1
}

Write-Output "startup source policy tests passed"
