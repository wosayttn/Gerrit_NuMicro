#!/bin/bash

set -e

proj_path="$1"
if [ -z "$proj_path" ]; then
  echo "??Error: Missing project file path (.csolution.yml)"
  echo "Usage: ./vcpkg_buld.sh <your_project.csolution.yml>"
  exit 1
fi

proj_dir=$(dirname "$proj_path")
proj=$(basename "$proj_path")

#proj_name="${proj%.csolution.yml}"
#if [[ "$proj_name" != "NuBL33" ]]; then
#    exit 0 #PASS
#fi

cd "$proj_dir"
#echo "current -> $(pwd)"
echo "Building: $proj_path"

# Generate env.json
echo "?”§ Activating vcpkg environment..."
vcpkg activate --downloads-root="${GITHUB_WORKSPACE:-$(pwd)}/.vcpkg/downloads" --json=env.json

# Add PATH
echo "Preserving vcpkg PATH ..."
jq -r '.paths.PATH[]' env.json >> "${GITHUB_PATH:-./.github_path_tmp}"

# Add ENV
echo "Preserving vcpkg ENV ..."
jq -r '.tools | to_entries[] | "\(.key)=\(.value)"' env.json >> "${GITHUB_ENV:-./.github_env_tmp}"

# Apply env in shell
echo "?”§ Applying toolchain environment from env.json ..."
eval $(jq -r '.tools | to_entries[] | "export \(.key)=\(.value)"' env.json)
export PATH="$(jq -r '.paths.PATH[]' env.json | paste -sd ':' -):$PATH"

# Check toolchain
echo "??Compiler path: $(which arm-none-eabi-gcc)"
arm-none-eabi-gcc --version

# run cbuild clean & build
echo "?“¦ Running cbuild (update-rte & packs)..."

# List all context in solution file.
csolution_cxt=`cbuild list contexts "$proj"`

# BUILD_CONTEXT_FILTER: all, armclang, gcc, or llvm (default: llvm).
# Set by .github/workflows/VSCode.yml; llvm keeps CI fast because the
# AC6/GCC contexts already pass and only LLVM fails.
context_filter="${BUILD_CONTEXT_FILTER:-llvm}"

# cbuild 
for cxt in $csolution_cxt; do

    case "$context_filter" in
      all)
        ;;
      llvm)
        case "${cxt^^}" in
          *LLVM*) ;;
          *)
            echo "Skipping non-LLVM context $cxt (BUILD_CONTEXT_FILTER=$context_filter)"
            continue
            ;;
        esac
        ;;
      gcc)
        case "${cxt^^}" in
          *GNUC*) ;;
          *)
            echo "Skipping non-GCC context $cxt (BUILD_CONTEXT_FILTER=$context_filter)"
            continue
            ;;
        esac
        ;;
      armclang)
        case "${cxt^^}" in
          *ARMCLANG*) ;;
          *)
            echo "Skipping non-ARMCLANG context $cxt (BUILD_CONTEXT_FILTER=$context_filter)"
            continue
            ;;
        esac
        ;;
      *)
        echo "Unknown BUILD_CONTEXT_FILTER '$context_filter', building all contexts"
        ;;
    esac

    echo "Build $cxt in $proj"

    cbuild "$proj" --context $cxt --packs --update-rte -d -v 

    # Due to RTE and Schema checking issue. Ignore error here.
#set +e
#    cbuild setup "$proj" --context $cxt --packs --update-rte -S
#set -e
#    cbuild "$proj" -S --rebuild -d -v 

done

# Complete
vcpkg deactivate
echo "??Build complete: $proj"
