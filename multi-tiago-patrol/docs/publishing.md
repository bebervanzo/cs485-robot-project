# Publishing the project to GitHub

If the team already has a repository, clone it, copy this package's files into the appropriate place (do not overwrite teammates' work or remove its .git directory), review the diff and commit only your own changes.

For a new repository, create an empty GitHub repository named `multi-tiago-patrol` without a README, then run the following **from the extracted repository root**:

```bash
git init -b main
git add .
git status
git commit -m "Package multi-TIAGo patrol and reproducible evaluation"
read -rp 'Paste the empty GitHub repository clone URL: ' REPO_URL
git remote add origin "$REPO_URL"
git push -u origin main
```

Authenticate with your own GitHub account. Invite the teammates as collaborators, have them add/commit their own source and verified contribution descriptions, and add the real clone URL and demo video link to the README. Make the repo public only after confirming the team is permitted to publish its work; otherwise share access with the instructor. Confirm permission to redistribute any team code and agree on a license; no license has been invented here.

The GitHub Actions Jazzy package-only build will run on push; inspect the Actions tab before claiming a clean Jazzy build. The Humble simulation still needs the teammate fresh-workspace test.
