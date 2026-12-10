param(
    # Operator display/log language: zh = 中文, en = English.
    # debug = 完整诊断和界面；performance = 精简诊断、关闭 Gazebo 界面、RViz 15 FPS。
    [ValidateSet('debug','performance')][string]$RuntimeProfile = 'performance',
    [ValidateSet('zh','en')][string]$Language = 'en',
    # r1: preflight + automatic bridge/coordinator start + local live logs. Inference uses R1-Inference.ps1 separately.
    [ValidateSet('r1','local')][string]$CoordinatorHost = 'r1',
    # 各阶段参与车辆由地图 robots*.yaml 中的名称名单配置。
    [ValidateRange(30, 3600)][int]$Duration = 3600,
    [string]$Distro = 'Ubuntu-24.04',
    [ValidateSet('simple', 'competition', 'midterm', 'rooms', 'obstacle_rooms')][string]$Arena = 'obstacle_rooms',
    # Leave empty to use the selected arena's manifest. Count 0 means infer from the list.
    [ValidatePattern('^(?:[0-9]+:(?:normal|cooperative)(?:,[0-9]+:(?:normal|cooperative))*)$')][string]$Targets = '',
    [ValidateRange(0, 50)][int]$TargetCount = 0,
    # Task 2B opens an instruction window by default. A YAML plan runs without prompting.
    [string]$Task2BPlan = '',
    [switch]$Task2BInteractive = $true,
    [switch]$DisableTask2B,
    [ValidatePattern('^https?://[A-Za-z0-9.-]+(:[0-9]+)?/?$')][string]$R1Url = 'http://130.237.11.123:18080',
    [ValidateRange(0,232)][int]$DomainId = 86,
    [ValidateSet('mppi', 'dwb', 'rpp')][string]$Controller = 'rpp',
    [ValidateSet('lattice','navfn')][string]$Planner = 'lattice',
    [ValidateSet('config','true','false')][string]$DepthObstacles = 'config',
    [ValidateSet('native', 'pixi')][string]$Backend,
    [switch]$CheckOnly,
    [switch]$InCurrentWindow,
    [switch]$NavigationTest,
    [switch]$CooperativeRescue,
    [switch]$DisableCooperativeRescue,
    [switch]$SingleRobot,
    [switch]$TurnTest,
    [switch]$Scan360,
    [ValidateSet('forward','reverse','turn','axes','points')][string]$MotionTest,
    [ValidateSet('simple_points','u_wall','narrow_u','narrow_spaces')][string]$PointScenario = 'simple_points',
    [ValidateSet('map','rotated')][string]$MotionFrame = 'map',
    [switch]$MotionGoalOnly,
    [switch]$MPPIInvertLinear,
    [switch]$MPPISource,
    [switch]$RecoveryTest
)
$ErrorActionPreference = 'Stop'
$env:EDGEAI_LANGUAGE = $Language
$env:EDGEAI_RUNTIME_PROFILE = $RuntimeProfile
$env:EDGEAI_COORDINATOR_HOST = $CoordinatorHost
. (Join-Path $PSScriptRoot 'scripts/ros/windows-host-tools.ps1')
if (-not $Backend) {
    $backendFile = Join-Path $PSScriptRoot 'runtime/ros-backend'
    if ($env:EDGEAI_ROS_BACKEND) { $Backend = $env:EDGEAI_ROS_BACKEND }
    elseif (Test-Path -LiteralPath $backendFile) { $Backend = (Get-Content -LiteralPath $backendFile -Raw).Trim() }
    else { $Backend = 'native' }
}
if ($Backend -notin @('native', 'pixi')) { throw "Invalid ROS backend: $Backend" }
if ($MotionTest) { $TurnTest = $true }
# Default mission selection; explicit caller choices remain available.
if (-not $PSBoundParameters.ContainsKey('CooperativeRescue')) {
    $CooperativeRescue = ($Arena -ne 'simple' -and -not ($NavigationTest -or $TurnTest -or $RecoveryTest -or $Scan360))
}
if ($SingleRobot -or $DisableCooperativeRescue) { $CooperativeRescue = $false }
# Specialized test entries keep their own mode when the editable default is enabled.
$cooperativeRescueFlag = ([bool]$CooperativeRescue).ToString().ToLowerInvariant()
# End default mission selection.
if ($CooperativeRescue -and ($Arena -eq 'simple' -or $NavigationTest -or $TurnTest -or $RecoveryTest -or $Scan360)) { throw 'CooperativeRescue requires an integrated rescue arena.' }
if ($NavigationTest -and ($Scan360 -or $RecoveryTest)) { throw 'NavigationTest cannot combine Scan360 or recovery fault injection.' }
if ($Scan360 -and ($TurnTest -or $RecoveryTest)) { throw 'Scan360 cannot be combined with motion/recovery tests.' }
if ($MotionGoalOnly -and (-not $MotionTest -or $Controller -ne 'mppi')) { throw 'MotionGoalOnly requires an MPPI MotionTest.' }
if ($MPPIInvertLinear -and (-not $MotionTest -or $Controller -ne 'mppi')) { throw 'MPPIInvertLinear requires an MPPI MotionTest.' }
if ($MPPISource -and $Controller -ne 'mppi') { throw 'MPPISource requires Controller mppi.' }
if ($TurnTest -and $RecoveryTest) { throw 'Choose either TurnTest or RecoveryTest.' }
$linuxRoot = (& $wslExe -d $Distro -- wslpath -a -u ($PSScriptRoot.Replace('\','/')) | Out-String).Trim()
if ($LASTEXITCODE -ne 0) { throw 'Cannot resolve repository path in WSL.' }
$specializedTest = $NavigationTest -or $TurnTest -or $RecoveryTest -or $Scan360
$r1SshArgs = @()
if ($CoordinatorHost -eq 'r1' -and -not $specializedTest) {
    # WSL may inherit a PATH without OpenSSH. Use the Windows r1 alias and key.
    $windowsSsh = Join-Path $env:SystemRoot 'System32/OpenSSH/ssh.exe'
    if (Test-Path -LiteralPath (Join-Path $nativeSystem 'OpenSSH/ssh.exe') -PathType Leaf) {
        $linuxSsh = (& $wslExe -d $Distro -- wslpath -a -u ($windowsSsh.Replace('\','/')) | Out-String).Trim()
        if ($LASTEXITCODE -ne 0 -or -not $linuxSsh) { throw 'Cannot resolve Windows OpenSSH path in WSL.' }
        $r1SshArgs = @("EDGEAI_R1_SSH=$linuxSsh")
    }
}
if ($Task2BPlan -and $DisableTask2B) { throw 'Choose either Task2BPlan or DisableTask2B.' }
if (-not $PSBoundParameters.ContainsKey('Task2BInteractive') -and ($Task2BPlan -or $specializedTest)) {
    $Task2BInteractive = $false
}
if ($DisableTask2B) { $Task2BInteractive = $false }
$task2bArgs = @("EDGEAI_TASK2B_INTERACTIVE=$(([bool]$Task2BInteractive).ToString().ToLowerInvariant())", 'EDGEAI_TASK2B_PLAN=')
if ($Task2BInteractive) {
    if ($Task2BPlan -or $specializedTest) {
        throw 'Task2BInteractive requires an integrated mission without a fixed Task2BPlan.'
    }
}
if ($Task2BPlan) {
    if ($specializedTest) { throw 'Task2BPlan requires an integrated mission.' }
    $Task2BPlan = (Resolve-Path -LiteralPath $Task2BPlan).ProviderPath
    $linuxPlan = (& $wslExe -d $Distro -- wslpath -a -u ($Task2BPlan.Replace('\','/')) | Out-String).Trim()
    if ($LASTEXITCODE -ne 0) { throw 'Cannot resolve the Task 2B plan path in WSL.' }
    $task2bArgs[1] = "EDGEAI_TASK2B_PLAN=$linuxPlan"
}
& $wslExe -d $Distro -- env @r1SshArgs @task2bArgs "EDGEAI_COORDINATOR_HOST=$CoordinatorHost" "EDGEAI_RUNTIME_PROFILE=$RuntimeProfile" "EDGEAI_LANGUAGE=$Language" "EDGEAI_ROS_BACKEND=$Backend" "EDGEAI_DEPTH_OBSTACLES=$DepthObstacles" "EDGEAI_TARGETS=$Targets" "EDGEAI_TARGET_COUNT=$TargetCount" "EDGEAI_COOPERATIVE_RESCUE=$cooperativeRescueFlag" bash "$linuxRoot/scripts/simulation/start-autonomous-mission.sh" --check --duration $Duration --controller $Controller --planner $Planner --arena $Arena --domain $DomainId
if ($LASTEXITCODE -ne 0) { throw "Mission preflight failed (backend '$Backend', exit $LASTEXITCODE). See the check output above for the cause." }
if ($CheckOnly) { return }
if (-not $InCurrentWindow) {
    & (Join-Path $PSScriptRoot 'Stop-Simulation.ps1') -KeepProcessId $PID -Distro $Distro
    $consoleArgs = @('-NoLogo', '-NoProfile', '-NoExit', '-ExecutionPolicy', 'Bypass',
        '-File', "`"$PSCommandPath`"", '-InCurrentWindow', '-Duration', $Duration, '-Distro', "`"$Distro`"", '-Arena', $Arena, '-DomainId', $DomainId)
    $consoleArgs += @('-Controller', $Controller, '-Backend', $Backend, '-Language', $Language, '-RuntimeProfile', $RuntimeProfile)
    $consoleArgs += @('-Planner', $Planner, '-CoordinatorHost', $CoordinatorHost)
    $consoleArgs += @('-DepthObstacles', $DepthObstacles, '-TargetCount', $TargetCount)
    if ($Targets) { $consoleArgs += @('-Targets', $Targets) }
    if ($Task2BInteractive) { $consoleArgs += @('-Task2BInteractive', '-R1Url', $R1Url) }
    elseif (-not $Task2BPlan) { $consoleArgs += '-DisableTask2B' }
    if ($Task2BPlan) { $consoleArgs += @('-Task2BPlan', "`"$Task2BPlan`"") }
    if ($TurnTest) { $consoleArgs += '-TurnTest' }
    if ($NavigationTest) { $consoleArgs += '-NavigationTest' }
    if ($CooperativeRescue) { $consoleArgs += '-CooperativeRescue' } else { $consoleArgs += '-DisableCooperativeRescue' }
    if ($Scan360) { $consoleArgs += '-Scan360' }
    if ($MotionTest) { $consoleArgs += @('-MotionTest', $MotionTest) }
    $consoleArgs += @('-PointScenario', $PointScenario)
    $consoleArgs += @('-MotionFrame', $MotionFrame)
    if ($MotionGoalOnly) { $consoleArgs += '-MotionGoalOnly' }
    if ($MPPIInvertLinear) { $consoleArgs += '-MPPIInvertLinear' }
    if ($MPPISource) { $consoleArgs += '-MPPISource' }
    if ($RecoveryTest) { $consoleArgs += '-RecoveryTest' }
    if ($windowsTerminal) {
        Start-Process $windowsTerminal -ArgumentList (@('-w', 'new', 'new-tab', '--title', '"EdgeAI Autonomous Exploration"',
            '--suppressApplicationTitle', '-d', "`"$PSScriptRoot`"", "`"$windowsPowerShell`"") + $consoleArgs) -WorkingDirectory $PSScriptRoot -WindowStyle Normal
    } else {
        Start-Process $windowsPowerShell -ArgumentList $consoleArgs -WorkingDirectory $PSScriptRoot -WindowStyle Normal
    }
    Write-Host (Get-ProjectText '自主任务已在独立终端启动。' 'Autonomous mission opened in a separate terminal.')
    return
}
$Host.UI.RawUI.WindowTitle = if ($NavigationTest) { 'EdgeAI Navigation Test' } else { 'EdgeAI Autonomous Exploration' }
if ($NavigationTest) {
    Write-Host (Get-ProjectText "导航测试：静态真值地图 + Gazebo 真值定位 + Nav2 $Controller；ROS_DOMAIN_ID=$DomainId。" "Navigation test: static true map + Gazebo truth localization + Nav2 $Controller. ROS_DOMAIN_ID=$DomainId.")
    Write-Host (Get-ProjectText '使用 RViz 2D Goal Pose 选择导航点，Ctrl+C 停止本轮。' 'Use RViz 2D Goal Pose to select navigation goals. Ctrl+C stops this session.')
} else {
    Write-Host (Get-ProjectText "SLAM Toolbox + Nav2 $Controller + frontier_exploration_ros2；协作救援=$CooperativeRescue；后端=$Backend；ROS_DOMAIN_ID=$DomainId。" "SLAM Toolbox + Nav2 $Controller + frontier_exploration_ros2. Cooperative rescue=$CooperativeRescue. Backend=$Backend. ROS_DOMAIN_ID=$DomainId.")
    Write-Host (Get-ProjectText '机器人将在 Gazebo 中自主运动，Ctrl+C 停止本轮。' 'The robot moves autonomously in Gazebo. Ctrl+C stops this session.')
}
# Also cover callers invoking the worker directly.
& (Join-Path $PSScriptRoot 'Stop-Simulation.ps1') -KeepProcessId $PID -Distro $Distro -ProcessesOnly
$tag = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
$runName = "$tag-domain$DomainId"
if ($TurnTest) { $runName += '-turn' }
if ($RecoveryTest) { $runName += '-recovery' }
if ($NavigationTest) { $runName += '-navigation-test' }
$sessionDirectory = Join-Path $PSScriptRoot "tests/results/runs/$runName"
[void](New-Item -ItemType Directory -Path $sessionDirectory -Force)
[void](New-Item -ItemType File -Path (Join-Path $sessionDirectory 'events.log') -Force)
$linuxSession = "$linuxRoot/tests/results/runs/$runName"
$mapPath = "$linuxSession/map"
Write-Host (Get-ProjectText "本轮日志：$sessionDirectory" "Session logs: $sessionDirectory")
# The worker already streams events here. Open-ROS-Monitor.ps1 remains a manual tool.
$observer = $null
if ($RuntimeProfile -eq 'debug') {
$observer = Start-Process $windowsPowerShell -WindowStyle Hidden -PassThru -ArgumentList @('-NoProfile', '-ExecutionPolicy', 'Bypass',
    '-File', "`"$(Join-Path $PSScriptRoot 'scripts/capture/Observe-TestWindows.ps1')`"", '-SessionDirectory', "`"$sessionDirectory`"")
}
$captureAck = if ($RuntimeProfile -eq 'debug') { 'true' } else { 'false' }
$scanMode = if ($Scan360) { 'true' } else { 'false' }
$turnMode = if ($TurnTest) { 'true' } else { 'false' }
$recoveryMode = if ($RecoveryTest) { 'true' } else { 'false' }
$navigationTestMode = if ($NavigationTest) { 'true' } else { 'false' }
$motionAblation = if ($MotionGoalOnly) { 'goal_only' } else { '' }
$invertLinear = if ($MPPIInvertLinear) { 'true' } else { 'false' }
$mppiSourceFlag = if ($MPPISource) { 'true' } else { 'false' }
# Use the same managed Linux entry as a direct WSL invocation. PowerShell owns
# only Windows windows/capture; Linux owns test execution and history retention.
Write-Host (Get-ProjectText '正在启动 WSL 托管任务……' 'Starting the managed WSL test entry...')
$task2bWatcher = $null
if ($Task2BInteractive) {
    $task2bConsole = Join-Path $PSScriptRoot 'scripts/llm/Open-Task2B-Console.ps1'
    $task2bWatcher = Start-Process -FilePath $windowsPowerShell -WindowStyle Hidden -PassThru -ArgumentList @(
        '-NoLogo', '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', "`"$task2bConsole`"",
        '-SessionDirectory', "`"$sessionDirectory`"", '-Distro', "`"$Distro`"", '-R1Url', $R1Url, '-WaitForStage')
}
try {
& $wslExe -d $Distro -- env @r1SshArgs @task2bArgs "EDGEAI_COORDINATOR_HOST=$CoordinatorHost" "EDGEAI_RUNTIME_PROFILE=$RuntimeProfile" "EDGEAI_LANGUAGE=$Language" "EDGEAI_ROS_BACKEND=$Backend" "EDGEAI_DEPTH_OBSTACLES=$DepthObstacles" "EDGEAI_TARGETS=$Targets" "EDGEAI_TARGET_COUNT=$TargetCount" EDGEAI_MANAGED_SESSION=true "EDGEAI_COOPERATIVE_RESCUE=$cooperativeRescueFlag" "EDGEAI_GLOBAL_PLANNER=$Planner" "EDGEAI_NAVIGATION_TEST=$navigationTestMode" "EDGEAI_MPPI_USE_SOURCE=$mppiSourceFlag" "EDGEAI_MPPI_INVERT_LINEAR=$invertLinear" "EDGEAI_MOTION_FRAME=$MotionFrame" "EDGEAI_MOTION_ABLATION=$motionAblation" "EDGEAI_MOTION_TEST=$MotionTest" "EDGEAI_POINT_TEST_SCENARIO=$PointScenario" "EDGEAI_CONTROLLER=$Controller" "EDGEAI_SESSION_DIR=$linuxSession" "EDGEAI_SCAN360=$scanMode" "EDGEAI_TURN_TEST=$turnMode" "EDGEAI_RECOVERY_TEST=$recoveryMode" FORCE_COLOR=1 "EDGEAI_CAPTURE_ACK=$captureAck" bash $linuxRoot/scripts/simulation/start-autonomous-mission.sh $Duration $mapPath $Arena $DomainId
$result = $LASTEXITCODE
} finally {
    if ($task2bWatcher -and -not $task2bWatcher.WaitForExit(2000)) { $task2bWatcher.Kill() }
}
if ($observer -and -not $observer.WaitForExit(15000)) { $observer.Kill() }
Write-Host (Get-ProjectText "自主任务已结束（退出码 $result），窗口保留以便检查。" "Exploration process ended with code $result. The window stays open for inspection.")
if ($result -ne 0) { throw "Exploration failed with code $result." }
