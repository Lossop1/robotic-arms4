# 贡献约定

## 提交

一次提交只做一件可独立验证的事。提交前跑：

```
python tools/check.py
```

任一失败不提交。`check.py` 构建 C++ 实时层并跑全部离线/仿真测试；
硬件测试不在门禁内。

## 目录

根下只放元文件（README、CONTRIBUTING、LICENSE）、工具配置（`.gitignore`、`.gitattributes`）
和五个角色目录：`src/` `tests/` `tools/` `data/` `external/`。
新增文件按角色入桶，不放根目录。临时脚本用完即删，不提交。

## 路径

脚本里不写死绝对路径。仓库根用向上找 `.git` 的方式解析，数据路径统一从 `r4ctl/config.py`
的 `ROOT` 派生。

## 文档

- `README.md` 是唯一**用户说明书**：怎么装、怎么跑、台架流程。
- 架构决策放 `docs/adr/`，系统契约放 `docs/`，跨语言契约放 `contracts/`。
- 同一事实只写一处：README 只放指针，不复制契约细节。
