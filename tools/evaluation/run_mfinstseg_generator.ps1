[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [string]$AAGNetRoot,

    [Parameter(Mandatory = $true)]
    [string]$DatasetDir,

    [ValidateSet("large", "tiny")]
    [string]$DatasetScale = "large",

    [ValidateRange(1, 100000)]
    [int]$NumSamples = 100,

    [ValidateRange(1, 64)]
    [int]$NumWorkers = 1,

    [int]$Seed = 20261218
)

$ErrorActionPreference = "Stop"
$draftonRoot = (Resolve-Path (Join-Path $PSScriptRoot "../..")).Path
$aagnetRoot = (Resolve-Path $AAGNetRoot).Path
$generator = Join-Path $aagnetRoot "dataset/main.py"
$helperSource = Join-Path $draftonRoot "tools/evaluation/capture_mfinstseg_signatures.py"
$helperTarget = Join-Path $aagnetRoot "dataset/capture_mfinstseg_signatures.py"
$patch = Join-Path $draftonRoot "tools/evaluation/patches/aagnet-generator-signatures.patch"
$prepare = Join-Path $draftonRoot "tools/evaluation/prepare_mfinstseg_batch.py"
$dataset = [IO.Path]::GetFullPath($DatasetDir)

if (!(Test-Path $generator -PathType Leaf)) {
    throw "AAGNet generator not found: $generator"
}
if (!(Test-Path (Join-Path $aagnetRoot ".git") -PathType Container)) {
    throw "AAGNetRoot must be a Git working tree: $aagnetRoot"
}
if (Test-Path $dataset) {
    $existing = @(Get-ChildItem -LiteralPath $dataset -Force)
    if ($existing.Count -ne 0) {
        throw "Dataset output must be a new empty directory: $dataset"
    }
} else {
    New-Item -ItemType Directory -Path $dataset -Force | Out-Null
}

# Install the helper beside dataset/main.py. Do not overwrite a different helper
# that may contain local edits or unrelated reference-capture logic.
if (Test-Path $helperTarget -PathType Leaf) {
    $sourceHash = (Get-FileHash -LiteralPath $helperSource -Algorithm SHA256).Hash
    $targetHash = (Get-FileHash -LiteralPath $helperTarget -Algorithm SHA256).Hash
    if ($sourceHash -ne $targetHash) {
        throw "A different capture helper already exists: $helperTarget"
    }
} else {
    Copy-Item -LiteralPath $helperSource -Destination $helperTarget
}

# Applying the same patch twice is unsafe. Detect the fully applied state first;
# otherwise preflight and apply the patch through git.
git -C $aagnetRoot apply --reverse --check $patch 2>$null
$alreadyApplied = ($LASTEXITCODE -eq 0)
if (!$alreadyApplied) {
    git -C $aagnetRoot apply --check $patch
    if ($LASTEXITCODE -ne 0) {
        throw "AAGNet source does not match the generator patch. No source changes were applied."
    }
    git -C $aagnetRoot apply $patch
    if ($LASTEXITCODE -ne 0) {
        throw "Failed to apply the AAGNet generator patch."
    }
}

$env:MFINSTSEG_DATASET_DIR = $dataset
$env:MFINSTSEG_DATASET_SCALE = $DatasetScale
$env:MFINSTSEG_NUM_SAMPLES = [string]$NumSamples
$env:MFINSTSEG_NUM_WORKERS = [string]$NumWorkers
$env:MFINSTSEG_SEED = [string]$Seed

Write-Host "AAGNet root: $aagnetRoot"
Write-Host "Output: $dataset"
Write-Host "Scale: $DatasetScale; samples: $NumSamples; workers: $NumWorkers; seed: $Seed"
Write-Host "Generator patch already applied: $alreadyApplied"
Write-Host "Running the original AAGNet generator with the active PythonOCC environment..."

Push-Location $aagnetRoot
try {
    python dataset/main.py
    if ($LASTEXITCODE -ne 0) {
        throw "AAGNet generator failed with exit code $LASTEXITCODE"
    }
} finally {
    Pop-Location
}

$planPath = Join-Path $dataset "generation-plan.json"
if (!(Test-Path $planPath -PathType Leaf)) {
    throw "Generator did not write generation-plan.json"
}
$plan = Get-Content -LiteralPath $planPath -Raw | ConvertFrom-Json
$cases = @($plan.cases)
if ($cases.Count -ne $NumSamples) {
    throw "Generation plan has $($cases.Count) cases; expected $NumSamples"
}

$complete = 0
foreach ($case in $cases) {
    $caseId = [string]$case.case_id
    $stepPath = Join-Path $dataset ([string]$case.step)
    $signaturePath = Join-Path $dataset ([string]$case.face_signatures)
    $labelPath = Join-Path $dataset "labels/$caseId.json"
    if ((Test-Path $stepPath -PathType Leaf) -and
        (Test-Path $signaturePath -PathType Leaf) -and
        (Test-Path $labelPath -PathType Leaf)) {
        $complete++
    }
}

# Prepare truth for every planned case. Missing or malformed labels remain
# explicit coverage failures; they are never removed from the generation plan.
$prepareOutput = python $prepare $dataset
if ($LASTEXITCODE -ne 0) {
    throw "MFInstSeg truth preparation failed with exit code $LASTEXITCODE"
}
$prepared = ($prepareOutput -join [Environment]::NewLine) | ConvertFrom-Json

$result = [ordered]@{
    dataset_dir = $dataset
    planned_cases = $cases.Count
    triplet_files_present = $complete
    complete_triplets = $prepared.complete_triplets
    complete_triplet_rate = $prepared.complete_triplet_rate
    preparation_report = $prepared.preparation_report
    missing_step_files = @($prepared.missing_step_files)
    missing_label_files = @($prepared.missing_label_files)
    invalid_label_files = @($prepared.invalid_label_files)
    missing_signature_files = @($prepared.missing_signature_files)
    invalid_signature_files = @($prepared.invalid_signature_files)
    truth_manifest = (Join-Path $dataset "evaluation-manifest.json")
    next_command = ('cargo run --release --bin drafton -- --evaluate-batch "' + $planPath + '" "' + (Join-Path $dataset "results") + '"')
}
$result | ConvertTo-Json -Depth 6
