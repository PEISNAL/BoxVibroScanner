$ErrorActionPreference = "Stop"
$ProjectRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $ProjectRoot

Write-Host "=== BoxVibroScanner Portable Android APK Builder (CN Mirror Accelerated) ===" -ForegroundColor Cyan

# 1. Locate JDK 17
if (-not $env:JAVA_HOME -or -not (Test-Path "$env:JAVA_HOME\bin\java.exe")) {
    $jdkCandidates = @(
        "C:\Program Files\Microsoft\jdk-17.0.11.9-hotspot",
        "C:\Program Files\Eclipse Adoptium\jdk-17*"
    )
    foreach ($cand in $jdkCandidates) {
        $resolved = Resolve-Path $cand -ErrorAction SilentlyContinue | Select-Object -First 1
        if ($resolved -and (Test-Path "$($resolved.Path)\bin\java.exe")) {
            $env:JAVA_HOME = $resolved.Path
            break
        }
    }
}
if (-not $env:JAVA_HOME) {
    throw "JDK 17 not found. Please install JDK 17 or set JAVA_HOME."
}
$env:PATH = "$env:JAVA_HOME\bin;$env:PATH"
Write-Host "[OK] JAVA_HOME = $env:JAVA_HOME" -ForegroundColor Green

$ToolsCache = Join-Path $env:LOCALAPPDATA "BoxScannerBuildTools"
New-Item -ItemType Directory -Force -Path $ToolsCache | Out-Null

# 2. Ensure Portable Gradle 8.7 (Tencent Cloud High-Speed Mirror)
$GradleDir = Join-Path $ToolsCache "gradle-8.7"
$GradleBat = Join-Path $GradleDir "bin\gradle.bat"
if (-not (Test-Path $GradleBat)) {
    $gradleZip = Join-Path $ToolsCache "gradle-8.7-bin.zip"
    if (-not (Test-Path $gradleZip) -or ((Get-Item $gradleZip).Length -lt 134000000)) {
        Write-Host "[1/3] Downloading Gradle 8.7 (resumable via -C -)..." -ForegroundColor Yellow
        curl.exe -f -L -C - --retry 5 --retry-delay 2 -o $gradleZip "https://mirrors.aliyun.com/macports/distfiles/gradle/gradle-8.7-bin.zip"
    }
    Write-Host "Extracting Gradle 8.7..." -ForegroundColor Yellow
    Expand-Archive -Path $gradleZip -DestinationPath $ToolsCache -Force
}
Write-Host "[OK] Gradle = $GradleBat" -ForegroundColor Green

# 3. Ensure Android SDK (platforms;android-34 + build-tools;34.0.0)
$SdkRoot = if ($env:ANDROID_HOME -and (Test-Path $env:ANDROID_HOME)) {
    $env:ANDROID_HOME
} elseif (Test-Path "$env:LOCALAPPDATA\Android\Sdk") {
    "$env:LOCALAPPDATA\Android\Sdk"
} else {
    Join-Path $ToolsCache "android-sdk"
}
New-Item -ItemType Directory -Force -Path $SdkRoot | Out-Null

$Platform34 = Join-Path $SdkRoot "platforms\android-34"
if (-not (Test-Path $Platform34)) {
    $cmdlineZip = Join-Path $ToolsCache "commandlinetools-win.zip"
    $cmdlineLatest = Join-Path $SdkRoot "cmdline-tools\latest"
    $sdkManager = Join-Path $cmdlineLatest "bin\sdkmanager.bat"
    if (-not (Test-Path $sdkManager)) {
        if (-not (Test-Path $cmdlineZip) -or ((Get-Item $cmdlineZip).Length -lt 100000000)) {
            Write-Host "[2/3] Downloading Android Command-Line Tools via Google CDN..." -ForegroundColor Yellow
            curl.exe -f -L --retry 3 -o $cmdlineZip "https://dl.google.com/android/repository/commandlinetools-win-11076708_latest.zip"
        }
        $extractTmp = Join-Path $ToolsCache "cmdline-extract"
        if (Test-Path $extractTmp) { Remove-Item -Recurse -Force $extractTmp }
        Expand-Archive -Path $cmdlineZip -DestinationPath $extractTmp -Force
        New-Item -ItemType Directory -Force -Path (Join-Path $SdkRoot "cmdline-tools") | Out-Null
        if (Test-Path $cmdlineLatest) { Remove-Item -Recurse -Force $cmdlineLatest }
        Move-Item -Path (Join-Path $extractTmp "cmdline-tools") -Destination $cmdlineLatest
    }

    Write-Host "[3/3] Accepting Android SDK licenses & installing Android 34 SDK + Build-Tools..." -ForegroundColor Yellow
    $yesInput = ("y`r`n" * 25)
    $yesInput | & $sdkManager --sdk_root="$SdkRoot" --licenses | Out-Null
    $yesInput | & $sdkManager --sdk_root="$SdkRoot" "platforms;android-34" "build-tools;34.0.0"
}

$env:ANDROID_HOME = $SdkRoot
$env:ANDROID_SDK_ROOT = $SdkRoot
$escapedSdk = $SdkRoot.Replace("\", "\\").Replace(":", "\:")
Set-Content -Path (Join-Path $ProjectRoot "local.properties") -Value "sdk.dir=$escapedSdk" -Encoding ASCII
Write-Host "[OK] ANDROID_SDK_ROOT = $SdkRoot" -ForegroundColor Green

# 4. Run JUnit Physics Tests & Assemble Installable Debug APK
Write-Host "Running 6-Wall Tomography JUnit Tests & Building APK..." -ForegroundColor Cyan
& $GradleBat testDebugUnitTest assembleDebug --no-daemon

$BuiltApk = Join-Path $ProjectRoot "app\build\outputs\apk\debug\app-debug.apk"
$DestApk = Join-Path $ProjectRoot "BoxVibroScanner-debug.apk"
if (Test-Path $BuiltApk) {
    Copy-Item -Path $BuiltApk -Destination $DestApk -Force
    Write-Host "`n[SUCCESS] APK Ready to Install on Android Phone:" -ForegroundColor Green
    Write-Host "  -> $DestApk" -ForegroundColor Cyan
} else {
    throw "APK output not found at $BuiltApk"
}
