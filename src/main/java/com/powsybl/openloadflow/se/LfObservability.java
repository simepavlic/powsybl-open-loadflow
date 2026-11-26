/**
 * Copyright (c) 2026, Elia Group (https://www.eliagroup.eu)
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/.
 * SPDX-License-Identifier: MPL-2.0
 */
package com.powsybl.openloadflow.se;

import com.powsybl.openloadflow.network.LfBranch;
import com.powsybl.openloadflow.network.LfBus;

import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;

/**
 * Which parts of one {@link com.powsybl.openloadflow.network.LfNetwork} a set of readings
 * determines, as {@link ObservabilityAnalysis} found it.
 *
 * <p>An island depends on where the readings are and not on connectivity alone, so one connected
 * component can hold several. Each observable island can be estimated from the readings inside it
 * and carries an angle reference of its own, since nothing ties its angles to another island's.</p>
 *
 * @author Šime Pavlić {@literal <sime.pavlic at kickstage.com>}
 */
public final class LfObservability {

    /** The values of {@code ObservabilityResult.IslandStatus} an analysis of this kind tells apart. */
    public enum IslandStatus {
        /** The readings determine the state of every bus in the island. */
        OBSERVABLE,
        /** The readings leave the state of the island undetermined. */
        NON_OBSERVABLE
    }

    /**
     * A connected set of buses sharing one status.
     *
     * @param number         the number of the island, from 1, in the order of the network's buses
     * @param status         whether the readings determine the state of the island
     * @param busIds         the buses of the island
     * @param referenceBusId the bus an estimate of this island counts its angles from, the network's
     *                       own reference bus where the island holds it; null for an island that is
     *                       not observable
     */
    public record Island(int number, IslandStatus status, List<String> busIds, String referenceBusId) {

        public Island {
            Objects.requireNonNull(status);
            busIds = List.copyOf(busIds);
        }
    }

    private final List<Island> islands;

    private final Map<String, Island> islandOfBus = new HashMap<>();

    private final List<String> unobservableBranchIds;

    private final boolean[] relevant;

    /** Whether each reading can be spared, null where the analysis does not say; null as a whole where it was not asked. */
    private final Boolean[] redundant;

    /** The number of the observable island each bus lies in, 0 for a bus that is not observable. */
    private final int[] observableIsland;

    private final boolean[] referenceBus;

    LfObservability(List<Island> islands, List<String> unobservableBranchIds, boolean[] relevant, Boolean[] redundant,
                    int[] observableIsland, boolean[] referenceBus) {
        this.islands = List.copyOf(islands);
        this.unobservableBranchIds = List.copyOf(unobservableBranchIds);
        this.relevant = relevant;
        this.redundant = redundant;
        this.observableIsland = observableIsland;
        this.referenceBus = referenceBus;
        for (Island island : this.islands) {
            island.busIds().forEach(busId -> islandOfBus.put(busId, island));
        }
    }

    /** The observable and the non-observable islands, which between them hold every bus once. */
    public List<Island> getIslands() {
        return islands;
    }

    /** The island holding this bus, empty for a bus the network does not have. */
    public Optional<Island> getIsland(String busId) {
        return Optional.ofNullable(islandOfBus.get(busId));
    }

    /**
     * Whether the readings determine the whole network: every bus is observable and so is every
     * branch connected at both ends. Two observable islands with an unobservable branch between
     * them are not that, since the angle of one against the other stays open.
     */
    public boolean isFullyObservable() {
        return unobservableBranchIds.isEmpty() && islands.stream().allMatch(island -> island.status() == IslandStatus.OBSERVABLE);
    }

    /**
     * The branches whose flow the readings leave undetermined: those inside an island that is not
     * observable and those between two islands.
     */
    public List<String> getUnobservableBranchIds() {
        return unobservableBranchIds;
    }

    /**
     * Whether an estimate of the observable islands uses this reading. It does not where the
     * reading sits in an island that is not observable, on a branch between two islands, or is the
     * injection of a bus with such a branch, which says nothing about one island alone.
     *
     * @param reading the position of the reading in the list the analysis was given
     * @return whether the reading takes part in an estimate of the observable islands
     */
    public boolean isRelevant(int reading) {
        return relevant[reading];
    }

    /**
     * Whether its island would stay observable without this reading. False marks a critical
     * reading, whose error no other reading can show. Empty where the analysis does not say: when
     * it was not asked for critical readings, and for a reading that is not relevant, a current
     * magnitude, or a reading at the connected end of a branch open at the other. The answer is by
     * placement, with active and reactive readings kept apart, so an estimate can still find a
     * little redundancy in a reading called critical here.
     *
     * @param reading the position of the reading in the list the analysis was given
     * @return whether the reading can be spared, or empty where the analysis does not say
     */
    public Optional<Boolean> isRedundant(int reading) {
        return redundant == null ? Optional.empty() : Optional.ofNullable(redundant[reading]);
    }

    /** One sentence saying how much of the network the readings determine. */
    public String describe() {
        long observableIslands = islands.stream().filter(island -> island.status() == IslandStatus.OBSERVABLE).count();
        int observableBuses = 0;
        for (int island : observableIsland) {
            observableBuses += island > 0 ? 1 : 0;
        }
        return "Where the readings are determines the state of " + observableBuses + " of " + observableIsland.length + " buses, in "
                + observableIslands + (observableIslands == 1 ? " observable island" : " observable islands") + ", and leaves "
                + unobservableBranchIds.size() + (unobservableBranchIds.size() == 1 ? " branch" : " branches") + " unobservable";
    }

    /** The number of the observable island this bus lies in, 0 for a bus that is not observable. */
    int observableIsland(LfBus bus) {
        return observableIsland[bus.getNum()];
    }

    /** Whether an estimate holds the angle of this bus fixed. */
    boolean isReference(LfBus bus) {
        return referenceBus[bus.getNum()];
    }

    /** Whether both ends of this branch lie in one observable island, so that its flow follows from the estimate. */
    boolean isObservable(LfBranch branch) {
        LfBus bus1 = branch.getBus1();
        LfBus bus2 = branch.getBus2();
        return bus1 != null && bus2 != null && observableIsland[bus1.getNum()] > 0
                && observableIsland[bus1.getNum()] == observableIsland[bus2.getNum()];
    }
}
