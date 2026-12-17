SPARK-X1000 Mini SoC — Complete Phase DV Verification Plan Package (v2.0)
==========================================================================
Total Testcases : 768 (728 UT across 13 IPs + 40 SoC ST Phase A & B)
Core Functional : 408 TCs (53.1% focus on Core Functional Features)
Bound SVAs      : 113 Assertions (13 IP SVA suites + 6 SoC Top SVAs)
Covergroups     : 98 Functional & Cross Covergroups (Target 100%)
Exclusions      : 41 Pre-Approved Code Coverage Exclusions

Contents:
  1. doc/02_verif_docs/spark_x1000_master_vplan_v2.0.xlsx
     - 17-sheet consolidated workbook (Dashboard, Priority/Sign-off Guide, 13 individual IP sheets, SoC ST sheet, Master SVA/Coverage/Exclusions).
  2. doc/02_verif_docs/spark_x1000_connectivity_matrix_v1.0.xlsx
     - 91 top-level connectivity checkpoints across 5 axes (Clock/Reset, IRQ, DMA, Pinmux, 4GB Memory Map).
  3. doc/02_verif_docs/per_ip_vplans/
     - 14 standalone 3-sheet Excel vPlans (01_sysctrl through 14_soc_st) for per-IP ownership.
