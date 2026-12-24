#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Compile the native service using the pinned build environment."""
from pathlib import Path
import runpy
import tomllib
connector = tomllib.loads(Path("/project/boards/erhai/board.toml").read_text())["power"]["ucsi_connector"]
here = Path(__file__).resolve().parent
drivers = runpy.run_path('/project/tools/build-support/drivers.py')
drivers['run']('python3', here.parent / 'display/dpu/board-header.py',
               '/project/boards/erhai/board.toml', '/build/ErhaiDpuBoard.h')
tables = Path('/build/DpQmpTables.h')
phy = runpy.run_path(str(here / 'dp-phy-tables.py'))
tables.write_text(phy['header'](phy['check'](here)), encoding='utf-8')
drivers['compile_driver']('Sm8750Dp', [here/'Sm8750Dp.cpp', here.parent/'display/Sm8750Dpu/Sm8750DpScanout.cpp'],
    [here, here.parent/'power/pump', tables.parent], [f'ERHAI_UCSI_CONNECTOR={connector}'], descriptor=here/'Sm8750Dp.json')
