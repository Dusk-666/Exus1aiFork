param(
    [string]$Sdk = "$env:USERPROFILE/Android/sdk",
    [string]$Output = "$PSScriptRoot/out/MazeRobot.apk"
)

$ErrorActionPreference = "Stop"
$buildTools = Join-Path $Sdk "build-tools/34.0.0"
$platform = Join-Path $Sdk "platforms/android-34/android.jar"
$web = Join-Path $PSScriptRoot "../pc_app/web"
$stage = Join-Path ([IO.Path]::GetTempPath()) ("maze-android-" + [Guid]::NewGuid())
$assets = Join-Path $stage "assets"
$classes = Join-Path $stage "classes"
$unsigned = Join-Path $stage "unsigned.apk"
$aligned = Join-Path $stage "aligned.apk"
$outputPath = [IO.Path]::GetFullPath($Output)
$utf8 = [Text.UTF8Encoding]::new($false)

function Invoke-BuildTool {
    param([string]$Program, [string[]]$Arguments)
    & $Program @Arguments
    if ($LASTEXITCODE -ne 0) { throw "$Program exited with $LASTEXITCODE" }
}

try {
    New-Item -ItemType Directory -Path $assets, $classes -Force | Out-Null
    $html = [IO.File]::ReadAllText((Join-Path $web "index.html"))
    $html = $html.Replace('<div class="top-right">', '<div class="top-right"><button type="button" class="btn sm" id="android-device">选择蓝牙设备</button>')
    $html = $html.Replace('PC 重建', '平板重建')
    $html = $html.Replace('<script src="app.js"></script>', '<script src="app.js"></script><script src="transport.js"></script>')
    if (!$html.Contains('id="android-device"') -or !$html.Contains('src="transport.js"')) {
        throw "Dashboard HTML has changed. Update Android asset staging."
    }
    $html = $html.Replace('<div class="seg">', '<div class="seg" hidden>').Replace('<div class="mini"><h3>MCU', '<div class="mini" hidden><h3>MCU')
    $html = $html.Replace('</head>', '<style>[hidden],#icp-mode-pill,#icp-hint,#quick [data-cmd="M"],#q-goal,#quick [data-cmd="Z"]{display:none!important}</style></head>')
    [IO.File]::WriteAllText((Join-Path $assets "index.html"), $html, $utf8)

    $app = [IO.File]::ReadAllText((Join-Path $web "app.js"))
    $post = [regex]'(?ms)^async function post\(url, body\) \{.*?^\}'
    $startup = [regex]'(?ms)^resize\(\);\r?\nif \(location\.search\.includes\("static"\)\).*\z'
    if (!$post.IsMatch($app) -or !$startup.IsMatch($app)) {
        throw "Dashboard startup has changed. Update Android asset staging."
    }
    $app = $post.Replace($app, 'async function post(url, body) { return robot.command(url, body); }', 1)
    $app = $startup.Replace($app, 'resize();', 1)
    $app = $app.Replace('COM10', 'HC-04').Replace('台架控制开启 · PC 会发 Z/M/S/U（正式计时跑请关闭）', '控制已开启 · 可发车和设置')
    $app = $app.Replace('已发送：', '已提交蓝牙发送：')
    [IO.File]::WriteAllText((Join-Path $assets "app.js"), $app, $utf8)
    Copy-Item -LiteralPath (Join-Path $web "style.css"), (Join-Path $PSScriptRoot "web/transport.js") -Destination $assets

    Invoke-BuildTool "javac" @("-parameters", "-encoding", "UTF-8", "--release", "11", "-classpath", $platform, "-d", $classes, (Join-Path $PSScriptRoot "src/MainActivity.java"))
    $jar = Join-Path $stage "classes.jar"
    Invoke-BuildTool "jar" @("cf", $jar, "-C", $classes, ".")
    Invoke-BuildTool (Join-Path $buildTools "d8.bat") @("--release", "--min-api", "23", "--lib", $platform, "--output", $stage, $jar)
    Invoke-BuildTool (Join-Path $buildTools "aapt.exe") @("package", "-M", (Join-Path $PSScriptRoot "AndroidManifest.xml"), "-I", $platform, "-A", $assets, "-F", $unsigned)
    Push-Location $stage
    try { Invoke-BuildTool (Join-Path $buildTools "aapt.exe") @("add", $unsigned, "classes.dex") }
    finally { Pop-Location }
    Invoke-BuildTool (Join-Path $buildTools "zipalign.exe") @("-f", "4", $unsigned, $aligned)
    $key = Join-Path $env:USERPROFILE ".android/debug.keystore"
    if (!(Test-Path -LiteralPath $key)) {
        New-Item -ItemType Directory -Path (Split-Path $key) -Force | Out-Null
        Invoke-BuildTool "keytool" @("-genkeypair", "-keystore", $key, "-storepass", "android", "-keypass", "android", "-alias", "androiddebugkey", "-keyalg", "RSA", "-keysize", "2048", "-validity", "10000", "-dname", "CN=Android Debug,O=Android,C=US")
    }
    $signed = Join-Path $stage "MazeRobot.apk"
    $signer = Join-Path $buildTools "apksigner.bat"
    Invoke-BuildTool $signer @("sign", "--ks", $key, "--ks-pass", "pass:android", "--ks-key-alias", "androiddebugkey", "--v4-signing-enabled", "false", "--out", $signed, $aligned)
    Invoke-BuildTool $signer @("verify", "--verbose", $signed)
    New-Item -ItemType Directory -Path (Split-Path $outputPath) -Force | Out-Null
    Copy-Item -LiteralPath $signed -Destination $outputPath -Force
    Write-Output $outputPath
} finally {
    $resolvedStage = Resolve-Path -LiteralPath $stage -ErrorAction SilentlyContinue
    if ($resolvedStage -and $resolvedStage.ProviderPath -eq [IO.Path]::GetFullPath($stage)) {
        Remove-Item -LiteralPath $resolvedStage.ProviderPath -Recurse -Force
    }
}
