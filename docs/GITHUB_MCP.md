# GitHub MCP 学习说明

## Git、GitHub CLI 与 MCP 的边界

本地 `git` 管理工作区、差异、提交和分支；GitHub CLI（`gh`）用明确的
命令创建远程仓库、推送代码以及管理常见 GitHub 对象；GitHub MCP 则把
GitHub API 封装为 Codex 可以选择和调用的结构化工具，例如读取仓库、搜索
代码、管理 Issue、Pull Request、Actions 和 Release。

MCP 不替代本地 Git：

```text
本地编辑与测试 -> git commit -> git/gh push
                               -> MCP读取或管理GitHub对象
```

尚未提交、尚未推送的本地修改只有 `git` 看得见，GitHub CLI 和 MCP 都看
不见。这是三者最重要的职责边界。

## 当前 Codex 配置

GitHub 官方远程 MCP 地址为：

```text
https://api.githubcopilot.com/mcp/
```

推荐通过 Codex CLI 登记服务器，并且只保存环境变量名，不把令牌写入配置：

```powershell
codex mcp add github `
  --url https://api.githubcopilot.com/mcp/ `
  --bearer-token-env-var GITHUB_PAT_TOKEN
```

该命令写入当前 Windows 用户的 `~/.codex/config.toml`。同一用户下的 Codex
桌面应用、CLI 和 IDE 扩展共享这份配置。使用 `codex mcp list` 或 Codex 中的
`/mcp` 查看服务器状态。

## 认证为什么与 gh 分开

`gh auth login` 的 OAuth 凭据保存在 Windows keyring 中，供 GitHub CLI 和
经 `gh auth setup-git` 配置的 Git HTTPS 操作使用。GitHub MCP 不会自动读取
这份凭据；远程 MCP 按 GitHub 官方 Codex 指南读取 `GITHUB_PAT_TOKEN`。

因此可能出现以下状态：

```text
gh 已登录，git push 可用
但 MCP 因缺少 GITHUB_PAT_TOKEN 仍无法访问 GitHub
```

建议在私有仓库创建后生成一个只允许访问该仓库的 fine-grained PAT。最初只
授予读取元数据和仓库内容的权限；需要让 MCP 创建 Issue 或修改 PR 时，再
增加对应的读写权限。不要把令牌粘贴到对话、仓库文件或普通 `.env` 提交中。

## 两种令牌注入方式

### 临时 CLI 学习会话

下面的做法只把令牌放进当前 PowerShell 进程，关闭会话后自动失效：

```powershell
$SecureToken = Read-Host "GitHub PAT" -AsSecureString
$Pointer = [Runtime.InteropServices.Marshal]::SecureStringToBSTR($SecureToken)
try {
  $env:GITHUB_PAT_TOKEN = [Runtime.InteropServices.Marshal]::PtrToStringBSTR($Pointer)
  codex
} finally {
  [Runtime.InteropServices.Marshal]::ZeroFreeBSTR($Pointer)
  Remove-Item Env:GITHUB_PAT_TOKEN -ErrorAction SilentlyContinue
}
```

### Codex 桌面应用

在 Windows“环境变量”中新增用户变量 `GITHUB_PAT_TOKEN`，然后完全退出并
重新打开 Codex。用户环境变量会持久保存；实验结束后如果不再使用，应删除
或轮换令牌。

## 推荐的对比实验

1. 新建一个尚未提交的本地修改，用 `git diff` 查看。此时 MCP 看不到它。
2. 提交并推送后，分别用 `gh repo view` 和 MCP 读取同一文件，观察命令输出
   与结构化工具结果的区别。
3. 用 `gh issue list` 获取 Issue，再让 MCP 查询同一列表。
4. 确认私有目标仓库后，让 MCP 创建一个测试 Issue，再用 `gh` 检查结果。
5. 撤销 PAT 或删除环境变量，观察 `git/gh` 仍可工作而 MCP 认证失效，从而
   验证两套凭据互不等价。

## 跨对话和跨设备规则

- 同一台电脑、同一 Windows 用户：`gh` 登录和全局 MCP 配置通常可被后续
  对话直接复用。
- MCP 还要求启动 Codex 时能读取 `GITHUB_PAT_TOKEN`；配置后需要重启应用。
- 换电脑或换 Windows 用户：需要重新配置和认证。
- 执行 `gh auth logout`、撤销 GitHub OAuth 授权、删除 PAT、令牌过期或组织
  策略变化后，需要重新认证。
- 即使已经登录，涉及创建仓库、Issue、PR、Release 或推送代码的外部写操作
  仍应在确认目标仓库和影响后执行。

## 官方参考

- OpenAI Codex MCP 文档：https://learn.chatgpt.com/docs/extend/mcp
- GitHub MCP Server：https://github.com/github/github-mcp-server
- GitHub 的 Codex 安装指南：
  https://github.com/github/github-mcp-server/blob/main/docs/installation-guides/install-codex.md
