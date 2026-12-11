# TODO

- **Add a cache for memory above 128 KB.** Only the low 128 KB of PDP-11 memory is in block RAM
  (fbe1739); every access above it still takes the slow path through the `ddr_mem` state machine,
  the AXI protocol converter and S_AXI_HP0 to DDR. Larger systems (RSTS, 2.11BSD) spend most of
  their time up there. Constraints:
  - Block RAM is tight: about 33 of 60 BRAM36 tiles are already used.
  - The cache must stay coherent with `pdp11-hostd`, whose MSCP and XU (DEUNA) emulation writes
    guest memory in DDR directly through `/dev/mem`.
