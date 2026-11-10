# 将当前项目上传到 GitHub

当前目录已经是 Git 仓库，远端 origin 是：

`https://github.com/HowardQIN9/Baling_simulation.git`

不需要先压缩成 ZIP，也不需要重新 git init。建议在新分支保存本次累计工作，再在 GitHub 上查看差异或合并。

```bash
cd /home/howard/bale_pickup_sim/Baling_simulation
git status --short
git switch -c feature/four-bale-mission
git add -A
git diff --cached --stat
```

确认暂存清单包括你希望保存的累计改动后：

```bash
git commit -m "Add four-bale handling mission and slip recovery"
git push -u origin feature/four-bale-mission
```

如果分支已存在，使用 `git switch feature/four-bale-mission`。如果 push 提示需要登录，按终端的 GitHub 身份验证提示操作，不要把凭据发到聊天中。

当前 `.gitignore` 已排除根目录的 `build/`、`.venv/`、`runs/`、`datasets/` 与 Python 缓存。Git 上传的是源代码、配置、测试及 docs 中选取的结果，不包括原始运行目录。完整原始试验数据需要另外备份，不能把 Git 提交当作 runs 的备份。

以上是以后手动发布时可使用的步骤。本次（2026-11-10）用户已明确授权助手提交并上传累计项目工作；当前计划与状态见 `todo/README.md`。
