/*
 * Copyright (c) 2027 ihiroky
 *
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include <stdbool.h>

#include <cormoran/pmw3610/pmw3610.pb.h>

/** @brief Execute GetSettings, Apply or Discard on this half.
 *
 * @return false, without touching `resp`, if `req` is another kind of request.
 */
bool pmw3610_settings_exec_handle(const cormoran_pmw3610_Request *req,
                                  cormoran_pmw3610_Response *resp);
