param(
 [ValidateSet('state','window','view','speed','enable','jog','stop')] [string]$Action='state',
 [int]$Number=0, [ValidateSet('plus','reduce')] [string]$Direction='plus'
)
$ErrorActionPreference='Stop'
[Console]::OutputEncoding=[Text.UTF8Encoding]::new($false)
Add-Type -AssemblyName UIAutomationClient,UIAutomationTypes
$ae=[System.Windows.Automation.AutomationElement]
$app=@(Get-Process -Name ArmRobotUA -ErrorAction SilentlyContinue | Where-Object { $_.MainWindowHandle -ne 0 -and $_.MainWindowTitle -eq 'ArmRobot调试终端' })
if ($app.Count -ne 1) { throw 'Open exactly one ArmRobotUA main window.' }
$root=$ae::FromHandle($app[0].MainWindowHandle)
if ($root.Current.ProcessId -ne $app[0].Id) { throw 'Window identity changed.' }
if ($Action -eq 'window') {
 if ($root.Current.IsOffscreen -or $root.Current.BoundingRectangle.IsEmpty) { throw 'Restore the ArmRobotUA window first.' }
 @{hwnd=$app[0].MainWindowHandle.ToInt64()} | ConvertTo-Json -Compress
 return
}
$cache=[System.Windows.Automation.CacheRequest]::new()
foreach ($prop in @($ae::NameProperty,$ae::AutomationIdProperty,$ae::ControlTypeProperty)) { $cache.Add($prop) }
function Read-Tree {
 $scope=$cache.Activate()
 try { $script:nodes=$root.FindAll([System.Windows.Automation.TreeScope]::Descendants,[System.Windows.Automation.Condition]::TrueCondition) }
 finally { $scope.Dispose() }
 $script:ids=@{}
 foreach ($node in $nodes) {
  $id=($node.Cached.AutomationId -split '\.')[-1]
  if ($id) { $ids[$id]=@($ids[$id] | Where-Object {$_})+@($node) }
 }
}
function By-Id($id) {
 if ($ids[$id].Count -ne 1) { throw "Control missing or ambiguous: $id" }
 $ids[$id][0]
}
function Button($name) {
 $matches=@($nodes | Where-Object { $_.Cached.Name -eq $name -and $_.Cached.ControlType.ProgrammaticName -eq 'ControlType.Button' })
 if ($matches.Count -ne 1) { throw "Button missing or ambiguous: $name" }
 $matches[0]
}
function Ready($node) {
 if (!$root.Current.IsEnabled -or !$node.Current.IsEnabled -or $node.Current.IsOffscreen -or $node.Current.BoundingRectangle.IsEmpty) { throw 'Restore the main window and show the required control.' }
}
function Invoke-Button($node) {
 Ready $node
 $node.GetCurrentPattern([System.Windows.Automation.InvokePattern]::Pattern).Invoke()
}
function Speed-Pattern {
 (By-Id 'spinBox_speedPercent').GetCurrentPattern([System.Windows.Automation.RangeValuePattern]::Pattern)
}
function Read-State {
 $values=[ordered]@{}
 foreach ($axis in @('J1','J2','J3','J4','J5','J6','X','Y','Z','RX','RY','RZ')) {
  $raw=(By-Id "label_feedback_${axis}_2").Cached.Name
  if ($raw -notmatch '^\s*([-+]?\d+(?:\.\d+)?)\s*(?:°|mm)\s*$') { throw "Unreadable feedback: $axis" }
  $values[$axis]=[double]::Parse($Matches[1],[cultureinfo]::InvariantCulture)
 }
 $status=(By-Id 'statusBar').FindAll([System.Windows.Automation.TreeScope]::Descendants,[System.Windows.Automation.Condition]::TrueCondition)
 $lines=@($status | ForEach-Object {$_.Current.Name.Trim()} | Where-Object {$_})
 [ordered]@{timestamp_utc=[datetime]::UtcNow.ToString('o');pid=$app[0].Id;connected=@($nodes | Where-Object {$_.Cached.Name -eq '已连接' -and $_.Cached.ControlType.ProgrammaticName -eq 'ControlType.Button'}).Count -eq 1;status=$lines;joint_status=(By-Id 'pushButton_state').Cached.Name;speed_percent=(Speed-Pattern).Current.Value;feedback=$values}
}
$mutex=[Threading.Mutex]::new($false,'Local\ArmRobotMcpCommand')
$locked=$false
try {
 if ($Action -in @('jog','enable','speed')) {
  try { $locked=$mutex.WaitOne(0) } catch [Threading.AbandonedMutexException] { $locked=$true }
  if (!$locked) { throw 'Another arm command is in progress.' }
 }
 Read-Tree
 if ($Action -eq 'stop') { Invoke-Button (Button '急停'); $result=@{action='software_stop';invoked=$true} }
 elseif ($Action -eq 'view') { Invoke-Button (By-Id 'btn_oglbegin'); $result=@{action='restore_3d_view';invoked=$true} }
 else {
  $before=Read-State
  $result=$before
  if ($Action -eq 'speed') {
   if ($Number -lt 1 -or $Number -gt 100) { throw 'Speed must be 1..100 percent.' }
   Ready (By-Id 'spinBox_speedPercent')
   (Speed-Pattern).SetValue($Number)
   if ((Speed-Pattern).Current.Value -ne $Number) { throw 'Speed readback mismatch.' }
   $result=@{speed_percent=$Number;previous=$before.speed_percent}
  }
  if ($Action -in @('jog','enable')) {
   $lines=@($before.status | ForEach-Object {($_ -replace '\s','').Replace('：',':')})
   if (!$before.connected -or $lines -notcontains '控制:CAN' -or $lines -notcontains '状态:正常' -or (($before.joint_status -replace '\s','').Replace('：',':')) -ne '关节状态:正常' -or $lines -notcontains '关节模式' -or $lines -notcontains '已达指定点') { throw 'Requires connected, healthy, stationary CAN joint mode.' }
   if ($before.speed_percent -lt 1 -or $before.speed_percent -gt 5) { throw 'Set speed to 1..5 percent for commissioning.' }
   if ($Action -eq 'jog') {
    if ($Number -lt 1 -or $Number -gt 6) { throw 'Joint must be 1..6.' }
    $node=By-Id "pushButton_J${Number}_${Direction}_3"
   } else { $node=Button '使能' }
   Invoke-Button $node
   Start-Sleep -Milliseconds 250
   Read-Tree
   $result=@{action=$Action;invoked=$true;before=$before;after=Read-State}
  }
 }
 $result | ConvertTo-Json -Depth 6 -Compress
} finally { if ($locked) {$mutex.ReleaseMutex()}; $mutex.Dispose() }
