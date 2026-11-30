# Security Policy

## 不要提交密钥

本仓库不包含任何 API key、访问令牌或密码。提交代码前请确认：

- 不要提交 `.env`、`build/`、`install/`、`log/`、`.vscode/`、`.claude/`；
- 不要在 README、issue、截图或日志里粘贴 API key；
- 构建日志可能记录完整环境变量（包括 `ANTHROPIC_AUTH_TOKEN` 等），**不要提交 `log/`**；
- 如果不小心提交了密钥：立即在服务商控制台**吊销/轮换**，然后清理 git 历史；只删除文件不够。

## 推荐检查

```bash
# 工作树与历史都要查
grep -RInE 'sk-[A-Za-z0-9_-]{20,}|ghp_[A-Za-z0-9]{20,}|github_pat_|AKIA[0-9A-Z]{16}' .
git log --all -p | grep -nE 'sk-[A-Za-z0-9_-]{20,}|ghp_[A-Za-z0-9]{20,}|ANTHROPIC_AUTH_TOKEN'
```

也可以使用 [gitleaks](https://github.com/gitleaks/gitleaks) 或 GitHub 的 Secret Scanning / Push Protection。

## 报告漏洞

请通过 GitHub Security Advisory 或邮件联系维护者，不要在公开 issue 中粘贴密钥或可被利用的细节。
