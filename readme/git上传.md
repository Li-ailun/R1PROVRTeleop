# ============================================================
# 1. GitHub
# ============================================================

cd /home/lixiang/PROJECT/R1PROVRTeleop
git switch main

git status --short

git add -A

git status --short
git diff --cached --name-status

git commit -m "这里写本次修改内容"

git push origin main


# ============================================================
# 2. Gitee public
# ============================================================

git switch gitee-public

# 让 public index 精确基于最新 main
git rm -rf --cached .
git checkout main -- .

# 永久排除私人 readme/
grep -qxF '/readme/' .gitignore || cat >> .gitignore <<'EOF'

# Private personal notes - never publish to Gitee
/readme/
EOF

git rm -r --cached --ignore-unmatch readme
git add .gitignore


# ============================================================
# 3. 上传前检查
# ============================================================

echo "===== MAIN VS GITEE PUBLIC CANDIDATE ====="
git diff --cached --name-status main