/**
 * Copyright (c) 2026, Elia Group (https://www.eliagroup.eu)
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/.
 * SPDX-License-Identifier: MPL-2.0
 */
package com.powsybl.openloadflow.se;

/**
 * What an estimation does when the readings leave part of the network undetermined. Mirrors
 * {@code StateEstimationParameters.UnobservablePolicy}.
 *
 * @author Šime Pavlić {@literal <sime.pavlic at kickstage.com>}
 */
public enum UnobservablePolicy {
    /** Refuse, for a pipeline where publishing a partial estimate is worse than failing. */
    THROW,
    /** Report the network as unobservable and estimate nothing of it. */
    SKIP_COMPONENT,
    /** Estimate each observable island from the readings inside it, with an angle reference of its own. */
    ESTIMATE_OBSERVABLE_ISLANDS
}
