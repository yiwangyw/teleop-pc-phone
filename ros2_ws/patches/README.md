# easy_handeye2 integration

This project modifies [easy_handeye2 at 0ad1ddd](https://github.com/marcoesposito1988/easy_handeye2/tree/0ad1ddddbbc9a3cc7d3695ad53d04f1a5b82e598)
by Marco Esposito. The local changes in [easy_handeye2.patch](easy_handeye2.patch)
are distributed under the upstream [GNU LGPL v3](LICENSE.LGPL-3.0), which
incorporates [GNU GPL v3](COPYING).

The patch defers Qt client initialization, saves samples with calibrations,
reports rejected samples and implements timestamp synchronization and freshness
checks for the phone tracker. It contains only the diff against the pinned
revision. [prepare_handeye.sh](../../scripts/prepare_handeye.sh) checks out that
revision into the ignored `.deps/` directory and applies the patch at build
time. To inspect the result, run `git -C .deps/easy_handeye2 diff` from the root.
