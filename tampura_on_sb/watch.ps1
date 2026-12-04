# watch: the TAMPURA planner on our table for one seed, in a window, to be watched (card C2).
# The same command an episode of the comparison runs (run_planner.py, set-up c2), with --vis 1.
# Never scored: with a window their executor animates every motion instead of teleporting, so a
# watched run takes longer than a counted one, and it writes into its own folder.
#   pwsh -NoProfile -File tampura_on_sb\watch.ps1 -Seed 3            in a window
#   pwsh -NoProfile -File tampura_on_sb\watch.ps1 -Seed 3 -Headless  no window, the console only
#   pwsh -NoProfile -File tampura_on_sb\watch.ps1 -Seed 197 -Target blue_object
#                                 another target than the one our own run draws for the seed
#   pwsh -NoProfile -File tampura_on_sb\watch.ps1 -Seed 3 -DryRun    prints the command, runs nothing
# Our own arm on the same seed is `run boxels -Seed 3`.
# Without -Target the glue takes the seed's only hidden target, or replicates our driver's draw
# among several; the record names the object and how it was chosen.
# The run takes the pipeline lock like every run (it waits while another run holds it and says
# who), carries SB_RUN, so `run ps` lists it and `run kill` ends it, and refuses to start while
# another run that `run` started is going.  Closing the window or Ctrl-C ends it for good: a
# closed window leaves PyBullet's client busy in C (BF#51), so the window is watched from here
# and tools/run_procs.sh ends what is left.
# The run's folder: watch_s<seed>_<stamp>_c2planner under -SaveRoot, by default the main
# checkout's folder of watched runs (..\Semantic_Boxels\archive\...\bf\gui_runs, which
# tools\prune_runs.ps1 keeps to its retention), else this checkout's logs\.
param(
    [Parameter(Mandatory)][int]$Seed,
    [string]$Target = '',
    [switch]$Headless,
    [switch]$DryRun,
    [string]$SaveRoot = ''
)
$ErrorActionPreference = 'Stop'
function ConvertTo-WslPath([string]$path) {
    '/mnt/' + $path.Substring(0, 1).ToLowerInvariant() + ($path.Substring(2) -replace '\\', '/')
}
$root = Split-Path $PSScriptRoot -Parent
$S = ConvertTo-WslPath $root
$PROCS = "tr -d '\r' < $S/tools/run_procs.sh | bash -s --"
if ($Target -and $Target -notmatch '^\w+$') {
    Write-Host "watch: -Target takes an object's name like blue_object, not '$Target'" -ForegroundColor Yellow
    exit 2
}
if (-not $SaveRoot) {
    $main = Join-Path (Split-Path $root -Parent) 'Semantic_Boxels\archive\tampura_bridge_plan_2026-10-25\bf\gui_runs'
    $SaveRoot = if (Test-Path -LiteralPath $main) { $main } else { Join-Path $root 'logs' }
}
$kind = if ($Headless) { 'headless' } else { 'watch' }
$vis = if ($Headless) { 0 } else { 1 }
$mine = "${kind}_s${Seed}_$(Get-Date -Format 'yyyy-MM-dd_HH-mm-ss')_c2planner"
$folder = Join-Path $SaveRoot $mine
$save = ConvertTo-WslPath $folder
$tgt = if ($Target) { " --sb-target $Target" } else { '' }
# The episode's command as tampura_on_sb/batch.py builds it (t_command): arm T's venv with its
# bin first on PATH (SymK shells out to a bare `python`), the checkout on PYTHONPATH, the run's
# folder as cwd (TAMPURA writes temp/ relative to it), find_dice.yml as shipped.
$run = "TW=/root/tampura-work; mkdir -p $save && cd $save && " +
       "PATH=`$TW/.venv/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin VIRTUAL_ENV=`$TW/.venv " +
       "PYTHONPATH=$S PYTHONHASHSEED=0 PYTHONDONTWRITEBYTECODE=1 " +
       "`$TW/.venv/bin/python -u $S/tampura_on_sb/run_planner.py " +
       "--config `$TW/tampura_environments/env_configs/find_dice.yml --task find_dice_sb " +
       "--global-seed $Seed --sb-seed $Seed --sb-occluders 2 --sb-setup c2 --vis $vis --save-dir $save/run$tgt"
# The lock and SB_RUN as run.ps1 has them (TB-17, rule 7).  No double quotes: the command
# reaches bash through wsl.exe's command line.
$q = $run.Replace("'", "'\''")
$cmd = "export SB_RUN=1; L=`${RUN_PROCS_LOCK:-/root/sb_pipeline.lock}; flock -n `$L true || " +
       "{ echo watch: waiting for the pipeline lock `$L, one episode at a time. Now:; $PROCS ps; }; " +
       "exec flock `$L bash -c '$q'"
if ($DryRun) { Write-Output $cmd; return }

$busy = wsl -e bash -c "$PROCS busy"
if ($busy) {
    Write-Host 'watch: a run started by run is still going, never two at once:' -ForegroundColor Yellow
    $busy | ForEach-Object { Write-Host "  $_" -ForegroundColor Yellow }
    Write-Host '  a ghost (its window closed, its terminal gone)?   run kill   ends the ones run started' -ForegroundColor Yellow
    exit 2
}
Write-Host "watch: the TAMPURA planner on our table, seed $Seed, set-up c2; its folder is $folder" -ForegroundColor Cyan
$psi = [System.Diagnostics.ProcessStartInfo]::new('wsl.exe')
foreach ($a in '-e', 'bash', '-lc', $cmd) { $psi.ArgumentList.Add($a) }
$psi.UseShellExecute = $false
$t0 = Get-Date
$p = [System.Diagnostics.Process]::Start($psi)
$seen = $false
$ended = ''
try {
    while (-not $p.HasExited) {
        Start-Sleep -Milliseconds 700
        if ($Headless -or $ended) { continue }
        # WSLg shows the window to Windows as an msrdc.exe window titled 'Bullet Physics ...'
        $open = @(Get-Process -Name msrdc -ErrorAction SilentlyContinue |
                  Where-Object { $_.MainWindowTitle -like '*Bullet Physics*' }).Count
        if ($open -gt 0) { $seen = $true }
        elseif ($seen -and -not $p.WaitForExit(3000)) {       # a run that is ending closes its own window
            $ended = 'the window was closed'
            $null = wsl -e bash -c "$PROCS kill-mine '$mine' $([int]((Get-Date) - $t0).TotalSeconds + 60)"
        }
    }
} finally {
    if (-not $p.HasExited -and -not $p.WaitForExit(3000)) {
        $ended = 'the launcher was stopped'
        $null = wsl -e bash -c "$PROCS kill-mine '$mine' $([int]((Get-Date) - $t0).TotalSeconds + 60)"
        $null = $p.WaitForExit(5000)
    }
}
$code = $p.ExitCode
if ($ended) { Write-Host "watch: $ended, so the run was ended from here; nothing of it is left in WSL" -ForegroundColor Yellow }
elseif ($code -eq 130) { Write-Host 'watch: interrupted (Ctrl-C ends the run at once; its files stay as they were)' -ForegroundColor Yellow }

# What the run recorded, in a few lines.
$record = Join-Path $folder 'run\tampura_on_sb_episode.json'
if (Test-Path -LiteralPath $record) {
    try {
        $r = Get-Content -Raw -LiteralPath $record | ConvertFrom-Json
        $done = @($r.actions | Where-Object { $_ -and $_ -notlike 'no-op*' })
        Write-Host ''
        Write-Host "watch: $($r.status) after $([int]((Get-Date) - $t0).TotalSeconds) s; target $($r.scene.target) ($($r.scene.target_source))"
        if ($r.status -eq 'done') {
            $color = if ($r.world_held) { 'Green' } else { 'Yellow' }
            Write-Host "  target held at the end (its world): $($r.world_held); its own reward: $($r.tampura_reward)" -ForegroundColor $color
            Write-Host "  $($done.Count) of its $($r.max_steps) steps were actions: $($done -join ', ')"
            Write-Host "  planning $([math]::Round($r.planning_s, 1)) s of $([math]::Round($r.loop_s, 1)) s in its loop"
        } elseif ($r.crash) {
            Write-Host "  $((($r.crash -split "`n") | Where-Object { $_.Trim() } | Select-Object -Last 1))" -ForegroundColor Yellow
        }
        Write-Host "  record: $record"
    } catch {
        Write-Host "watch: the record $record could not be read ($($_.Exception.Message))" -ForegroundColor Yellow
    }
} else {
    Write-Host "watch: the run left no record (exit code $code); its console is above" -ForegroundColor Yellow
}
exit $code
