# Private Android test build

This is the complete supplied QField 4.4.1 source with the Phase 5 overlay applied and a revised manual Android workflow. Keep private; obtain authorization before sharing protocol-derived code with third parties or hosted CI. No vendor specification or production signing keys are included. Upstream workflows are disabled in this test distribution.

1. Extract the archive. Open PowerShell in the QField-4.4.1 directory. Create an empty private repository named QField-Utility-Designation on GitHub (no initial README).
2. Run `git init -b main`, `git add .`, `git commit -m "QField 4.4.1 designation test"`, `git remote add origin https://github.com/YOUR-ORG/QField-Utility-Designation.git`, `git push -u origin main`. Authenticate using your own GitHub credentials. Never share credentials in chat.
3. In Actions, select Designation Android test build, Run workflow, main. Hosted builds may exceed runner time/disk limits if dependencies must compile from source. Optional authorized upstream cache credentials: repository secret QFIELD_NUGET_TOKEN and variable QFIELD_NUGET_USER. No cache token is required by default.
4. On success download designation-arm64-apk. Inspect badging.txt and install only the verified test package ch.opengis.qfield_designation_test on a test device. Test signing is not production signing; a fresh key may require uninstalling an earlier test build before updating (back up test data first).
5. If failure, download build logs or copy the first failing step and error. Native build and device testing have not been performed locally.

Use a disposable project with the supplied Designation Points schema. Confirm horizontal CRS and elevation reference before enabling capture. Check receiver connection, one point per log, attribute values, independent GNSS and cloud sync. No production deployment is configured.
