#!/bin/bash
set -eux -o pipefail

# Install pyenv at a fixed release, so every build gets the same one. To update,
# change the version (a tag of https://github.com/pyenv/pyenv) and build.
pyenv_version="v2.8.14"
git clone --depth 1 --branch "$pyenv_version" https://github.com/pyenv/pyenv.git ~/.pyenv

# Configure pyenv
cat << "EOF" >> ~/.profile
export PYENV_ROOT="$HOME/.pyenv"
command -v pyenv >/dev/null || export PATH="$PYENV_ROOT/bin:$PATH"
eval "$(pyenv init -)"
EOF

source ~/.profile

python_version="3.11.5"

# Install python
pyenv install $python_version

# Set python to default to pyenv in all shells for robot user
pyenv global $python_version
