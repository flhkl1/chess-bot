#!/bin/bash
# usage: rs_tree.sh TAG TREE SET TYPE CONTACT MU "HEADINGS"   (TREE = the old frozen-tree names; jobs share ONE sparse extraction per ref via shared_checkout.sh, RULES "SHARE one copy per commit")
tag=$1; tree=$2; shift 2
case "$tree" in
  s-a4fdcde4e89a) ref=refs/integ/train-a4fdcde4 ;;
  s-e3f1c84a91a4) ref=refs/integ/soft-e3f1c84a ;;
  *) echo "unknown tree $tree"; exit 2 ;;
esac
export CHECKOUT_PATHS="ik_chess src/robot calib/*.json hardware/so101_extended_print/tools hardware/so101_extended_print/*.json hardware/so101_extended_print/stl/springs"
bash ~/.cache/claude-scratch/agents/shared_checkout.sh contact $ref -- bash $HOME/.cache/claude-scratch/contact/rs_tree_inner.sh $tag "$@"
