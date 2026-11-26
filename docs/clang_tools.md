# C++ 开发工具

[← 返回 README](../README.md)

[![Ubuntu](https://img.shields.io/badge/Ubuntu-环境安装-E95420?logo=ubuntu&logoColor=white&style=flat-square)](#环境安装)
[![clangd](https://img.shields.io/badge/clangd-插件安装-2563EB?logo=llvm&logoColor=white&style=flat-square)](#插件安装)
[![C++](https://img.shields.io/badge/C%2B%2B-编辑器配置-00599C?logo=cplusplus&logoColor=white&style=flat-square)](#编辑器配置)
[![LLVM](https://img.shields.io/badge/LLVM-项目配置-475569?logo=llvm&logoColor=white&style=flat-square)](#项目配置)

`clang-format` 负责代码格式化，`clangd` 提供补全、跳转和诊断。以下以 Ubuntu 22.04 + VS Code 为例。

## 环境安装

```bash
sudo apt update
sudo apt install clangd clang-format
```

安装后可用 `clangd --version`、`clang-format --version` 检查。参考 [clangd 官方安装说明](https://clangd.llvm.org/installation)。

## 插件安装

在 VS Code 按 `Ctrl+Shift+X`，搜索 **clangd**，安装 clangd, Clang-Format

## 编辑器配置

项目的 [`.vscode/settings.json`](../.vscode/settings.json) 已配置 C++ 保存自动格式化：

```json
"[cpp]": {
    "editor.defaultFormatter": "llvm-vs-code-extensions.vscode-clangd",
    "editor.formatOnSave": true
}
```

## 项目配置

仓库已提供配置，无需重新创建：

| 文件 | 当前配置 |
| --- | --- |
| [`.clang-format`](../.clang-format) | Google 风格、四空格缩进、同行左花括号、不限制行宽 |
| [`.clangd`](../.clangd) | C++17，从 `build/` 读取编译数据库 |

先在仓库根目录编译，生成 `build/compile_commands.json`


