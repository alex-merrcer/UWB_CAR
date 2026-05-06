@echo off
setlocal EnableExtensions EnableDelayedExpansion
chcp 65001 >nul

REM ============================================================
REM  UWB_CAR_delete_and_recreate_github_repo.cmd
REM
REM  Purpose:
REM    Completely delete the GitHub repository UWB_CAR, then
REM    recreate an EMPTY repository with the SAME name.
REM
REM  Use this when you want the repository to become like a newly
REM  created empty GitHub repository, so that the first-upload script
REM  can run again without seeing an existing main branch.
REM
REM  This script:
REM    - DOES delete the GitHub repository alex-merrcer/UWB_CAR.
REM    - DOES recreate an empty GitHub repository with the same name.
REM    - DOES NOT modify your local UWB project files.
REM    - DOES NOT delete your local UWB .git folder.
REM
REM  Requirements:
REM    - GitHub CLI: gh
REM    - Logged in with: gh auth login
REM    - delete_repo permission may be required:
REM        gh auth refresh -h github.com -s delete_repo -s repo
REM
REM  After this script succeeds:
REM    Run UWB_first_upload.cmd again.
REM ============================================================

set "OWNER=alex-merrcer"
set "REPO=UWB_CAR"
set "OWNER_REPO=%OWNER%/%REPO%"
set "VISIBILITY=public"
set "DESCRIPTION=UWB CAR project"
set "LOCAL_PROJECT=E:\26512VSS\source\repos\IAP\UWB"

echo.
echo ============================================================
echo  DELETE AND RECREATE GITHUB REPOSITORY FOR UWB_CAR
echo ============================================================
echo.
echo Target repository:
echo   %OWNER_REPO%
echo.
echo GitHub URL:
echo   https://github.com/%OWNER_REPO%
echo.
echo Local UWB project path, will NOT be modified:
echo   %LOCAL_PROJECT%
echo.
echo Visibility after recreation:
echo   %VISIBILITY%
echo.
echo This operation is destructive on GitHub.
echo It will:
echo   1. Delete the existing GitHub repository if it exists.
echo   2. Recreate an EMPTY repository with the same name.
echo   3. Remove the old main branch because the old repository is deleted.
echo.
echo It will NOT delete or modify your local UWB project folder.
echo It will NOT delete your local .git folder.
echo.
echo WARNING:
echo   Deleting and recreating a repository may also remove GitHub-side data,
echo   such as issues, pull requests, releases, stars, watchers, settings,
echo   secrets, Actions history, branch protection rules, and collaborators.
echo.

where gh >nul 2>nul
if errorlevel 1 (
    echo [ERROR] GitHub CLI "gh" was not found.
    echo Install GitHub CLI first:
    echo   https://cli.github.com/
    pause
    exit /b 1
)

gh auth status >nul 2>nul
if errorlevel 1 (
    echo [ERROR] GitHub CLI is not logged in.
    echo Run:
    echo   gh auth login
    echo Then run this script again.
    pause
    exit /b 1
)

echo [INFO] Checking GitHub CLI permissions...
echo If deletion fails later, run this command once:
echo   gh auth refresh -h github.com -s delete_repo -s repo
echo.

echo To confirm DELETE and RECREATE, type exactly:
echo   RECREATE %OWNER_REPO%
echo.
set /p CONFIRM=Confirm: 

if not "%CONFIRM%"=="RECREATE %OWNER_REPO%" (
    echo.
    echo [CANCELLED] Confirmation text did not match.
    pause
    exit /b 1
)

echo.
echo To confirm again, type exactly:
echo   I UNDERSTAND THIS DELETES THE GITHUB REPO
echo.
set /p CONFIRM2=Confirm again: 

if not "%CONFIRM2%"=="I UNDERSTAND THIS DELETES THE GITHUB REPO" (
    echo.
    echo [CANCELLED] Second confirmation text did not match.
    pause
    exit /b 1
)

echo.
echo [STEP 1/3] Checking whether repository exists...
gh repo view "%OWNER_REPO%" >nul 2>nul
if errorlevel 1 (
    echo [INFO] Repository does not currently exist on GitHub.
    echo [INFO] Skipping deletion step.
) else (
    echo [STEP 2/3] Deleting existing GitHub repository:
    echo   %OWNER_REPO%
    echo.
    gh repo delete "%OWNER_REPO%" --yes
    if errorlevel 1 (
        echo.
        echo [ERROR] Delete failed.
        echo You may need delete_repo permission:
        echo   gh auth refresh -h github.com -s delete_repo -s repo
        echo.
        echo Or delete manually:
        echo   GitHub repo page ^> Settings ^> General ^> Danger Zone ^> Delete this repository
        pause
        exit /b 1
    )
    echo [OK] Repository deleted.
)

echo.
echo [INFO] Waiting a few seconds before recreation...
timeout /t 5 /nobreak >nul

echo.
echo [STEP 3/3] Creating new empty GitHub repository:
echo   %OWNER_REPO%
echo.

if /I "%VISIBILITY%"=="private" (
    gh repo create "%OWNER_REPO%" --private --description "%DESCRIPTION%"
) else (
    gh repo create "%OWNER_REPO%" --public --description "%DESCRIPTION%"
)

if errorlevel 1 (
    echo.
    echo [WARN] First create attempt failed. Waiting and retrying once...
    timeout /t 10 /nobreak >nul

    if /I "%VISIBILITY%"=="private" (
        gh repo create "%OWNER_REPO%" --private --description "%DESCRIPTION%"
    ) else (
        gh repo create "%OWNER_REPO%" --public --description "%DESCRIPTION%"
    )

    if errorlevel 1 (
        echo.
        echo [ERROR] Recreate failed.
        echo Possible reasons:
        echo   1. GitHub has not released the repo name yet. Wait 1 minute and retry.
        echo   2. Your gh account does not have permission to create this repo.
        echo   3. The repo already exists.
        pause
        exit /b 1
    )
)

echo.
echo [SUCCESS] Repository has been recreated as EMPTY:
echo   https://github.com/%OWNER_REPO%
echo.
echo The old main branch has been removed because the old repository was deleted.
echo The recreated repository is empty, like a newly created GitHub repository.
echo.
echo Next step:
echo   Run UWB_first_upload.cmd
echo.
echo Important:
echo   If GitHub blocks your upload due to secret scanning, remove real secrets
echo   from source files first. Do NOT bypass secret scanning for real keys.
echo.
pause
exit /b 0
