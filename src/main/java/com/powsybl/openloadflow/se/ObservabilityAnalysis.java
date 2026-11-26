/**
 * Copyright (c) 2026, Elia Group (https://www.eliagroup.eu)
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/.
 * SPDX-License-Identifier: MPL-2.0
 */
package com.powsybl.openloadflow.se;

import com.powsybl.openloadflow.ac.equations.AcEquationType;
import com.powsybl.openloadflow.network.LfBranch;
import com.powsybl.openloadflow.network.LfBus;
import com.powsybl.openloadflow.network.LfNetwork;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Objects;

/**
 * Topological observability analysis: which parts of a network a set of readings determines,
 * worked out from where the readings are. It needs no values and solves nothing, so it answers
 * before an estimation runs and whether or not one would converge.
 *
 * <p>Active power readings are taken to settle angles and reactive power and voltage readings to
 * settle magnitudes, the usual decoupling. Three things a full AC model would add are left out, so
 * the analysis can call a part unobservable that an estimation would still solve, and never the
 * reverse where the branch parameters are in general position:</p>
 * <ul>
 *   <li>a current magnitude, which does not settle a state on its own;</li>
 *   <li>the shunt admittance of branches and buses, which ties magnitudes to a level only
 *       weakly, so an island needs a voltage reading;</li>
 *   <li>a reading at the connected end of a branch open at the other.</li>
 * </ul>
 *
 * @author Šime Pavlić {@literal <sime.pavlic at kickstage.com>}
 */
public final class ObservabilityAnalysis {

    private static final int ACTIVE = 0;

    private static final int REACTIVE = 1;

    private final List<LfMeasurement> measurements;

    /** The branches that relate two buses, and where each branch of the network sits among them. */
    private final List<LfBranch> edges = new ArrayList<>();

    private final int[] edgeOf;

    private final int[] end1;

    private final int[] end2;

    /** How many readings there are of each quantity, since a quantity read twice is never critical. */
    private final int[][] flowReadings;

    private final int[][] injectionReadings;

    private final int[] voltageReadings;

    private final ObservableIslands islands;

    private final boolean[] relevant;

    private ObservabilityAnalysis(LfNetwork network, List<LfMeasurement> measurements) {
        this.measurements = List.copyOf(measurements);
        int busCount = network.getBuses().size();
        edgeOf = new int[network.getBranches().size()];
        Arrays.fill(edgeOf, -1);
        for (LfBranch branch : network.getBranches()) {
            if (branch.getBus1() != null && branch.getBus2() != null && branch.getBus1() != branch.getBus2()) {
                edgeOf[branch.getNum()] = edges.size();
                edges.add(branch);
            }
        }
        end1 = edges.stream().mapToInt(branch -> branch.getBus1().getNum()).toArray();
        end2 = edges.stream().mapToInt(branch -> branch.getBus2().getNum()).toArray();

        flowReadings = new int[2][edges.size()];
        injectionReadings = new int[2][busCount];
        voltageReadings = new int[busCount];
        for (LfMeasurement measurement : this.measurements) {
            int problem = problemOf(measurement.type());
            int element = measurement.element().getNum();
            switch (measurement.type()) {
                case BUS_TARGET_V -> voltageReadings[element]++;
                case BUS_TARGET_P, BUS_TARGET_Q -> injectionReadings[problem][element]++;
                default -> {
                    // a current magnitude places nothing, and neither does a reading on a branch open at one end
                    if (problem >= 0 && edgeOf[element] >= 0) {
                        flowReadings[problem][edgeOf[element]]++;
                    }
                }
            }
        }
        islands = new ObservableIslands(busCount, end1, end2, List.of(
                new ObservableIslands.Quantities(measured(flowReadings[ACTIVE]), measured(injectionReadings[ACTIVE]), null),
                new ObservableIslands.Quantities(measured(flowReadings[REACTIVE]), measured(injectionReadings[REACTIVE]), measured(voltageReadings))));
        relevant = new boolean[this.measurements.size()];
        for (int i = 0; i < relevant.length; i++) {
            relevant[i] = isRelevant(this.measurements.get(i));
        }
    }

    /**
     * The islands, without the critical readings.
     *
     * @param network      the network
     * @param measurements the readings, of which only the placement is used
     * @return the islands the readings determine, and which readings an estimate of them uses
     */
    public static LfObservability analyse(LfNetwork network, List<LfMeasurement> measurements) {
        return analyse(network, measurements, false);
    }

    /**
     * @param network          the network
     * @param measurements     the readings, of which only the placement is used
     * @param criticalReadings whether to also work out which readings cannot be spared, which costs
     *                         one search per measured quantity
     * @return the islands the readings determine, and what each reading contributes
     */
    public static LfObservability analyse(LfNetwork network, List<LfMeasurement> measurements, boolean criticalReadings) {
        Objects.requireNonNull(network);
        Objects.requireNonNull(measurements);
        ObservabilityAnalysis analysis = new ObservabilityAnalysis(network, measurements);
        boolean[] observable = analysis.islands.getObservable();
        boolean[] reference = new boolean[observable.length];
        int[] observableIsland = new int[observable.length];
        List<LfObservability.Island> reported = report(network.getBuses(), analysis.edges, analysis.islands.getIsland(), observable, reference,
                observableIsland);
        List<String> unobservableBranchIds = new ArrayList<>();
        for (int edge = 0; edge < analysis.end1.length; edge++) {
            if (!observable[analysis.end1[edge]] || analysis.islands.getUnobservableBranch()[edge]) {
                unobservableBranchIds.add(analysis.edges.get(edge).getId());
            }
        }
        return new LfObservability(reported, unobservableBranchIds, analysis.relevant, criticalReadings ? analysis.spare() : null,
                observableIsland, reference);
    }

    private static boolean[] measured(int[] readings) {
        boolean[] measured = new boolean[readings.length];
        for (int i = 0; i < readings.length; i++) {
            measured[i] = readings[i] > 0;
        }
        return measured;
    }

    private boolean isRelevant(LfMeasurement measurement) {
        boolean[] observable = islands.getObservable();
        int element = measurement.element().getNum();
        return switch (measurement.type()) {
            case BUS_TARGET_V -> observable[element];
            case BUS_TARGET_P, BUS_TARGET_Q -> observable[element] && islands.isInjectionRelevant(element);
            default -> {
                LfBranch branch = (LfBranch) measurement.element();
                int edge = edgeOf[element];
                if (edge >= 0) {
                    yield observable[end1[edge]] && !islands.getUnobservableBranch()[edge];
                }
                LfBus connected = branch.getBus1() != null ? branch.getBus1() : branch.getBus2();
                yield connected != null && observable[connected.getNum()];
            }
        };
    }

    /** Per reading, whether its island stays observable without it; null where nothing is said. */
    private Boolean[] spare() {
        Boolean[] spare = new Boolean[measurements.size()];
        for (int i = 0; i < spare.length; i++) {
            LfMeasurement measurement = measurements.get(i);
            int problem = problemOf(measurement.type());
            int element = measurement.element().getNum();
            if (!relevant[i] || problem < 0) {
                continue;
            }
            switch (measurement.type()) {
                case BUS_TARGET_V -> spare[i] = !islands.getNeeded(REACTIVE).level()[element] || voltageReadings[element] > 1;
                case BUS_TARGET_P, BUS_TARGET_Q -> spare[i] = !islands.getNeeded(problem).injection()[element] || injectionReadings[problem][element] > 1;
                default -> {
                    int edge = edgeOf[element];
                    if (edge >= 0) {
                        spare[i] = !islands.getNeeded(problem).flow()[edge] || flowReadings[problem][edge] > 1;
                    }
                }
            }
        }
        return spare;
    }

    private static int problemOf(AcEquationType type) {
        return switch (type) {
            case BUS_TARGET_P, BRANCH_TARGET_P1, BRANCH_TARGET_P2 -> ACTIVE;
            case BUS_TARGET_Q, BRANCH_TARGET_Q1, BRANCH_TARGET_Q2, BUS_TARGET_V -> REACTIVE;
            default -> -1;
        };
    }

    /**
     * Turns the split into islands to report. An observable island is one the estimation solves on
     * its own. Buses that are not observable are grouped by connectivity instead, so a stretch of
     * network without readings is one island and not one per bus. Marks the reference bus of each
     * observable island, and writes its number at each of its buses.
     */
    private static List<LfObservability.Island> report(List<LfBus> buses, List<LfBranch> edges, int[] island, boolean[] observable,
                                                       boolean[] reference, int[] observableIsland) {
        int busCount = buses.size();
        int[] group = new int[busCount];
        for (int bus = 0; bus < busCount; bus++) {
            group[bus] = bus;
        }
        // the first bus of each observable island stands for it
        int[] firstOfIsland = new int[busCount];
        Arrays.fill(firstOfIsland, -1);
        for (int bus = 0; bus < busCount; bus++) {
            if (observable[bus]) {
                if (firstOfIsland[island[bus]] < 0) {
                    firstOfIsland[island[bus]] = bus;
                }
                group[bus] = firstOfIsland[island[bus]];
            }
        }
        for (LfBranch edge : edges) {
            int bus1 = edge.getBus1().getNum();
            int bus2 = edge.getBus2().getNum();
            if (!observable[bus1] && !observable[bus2]) {
                group[MeasurementForest.root(group, bus1)] = MeasurementForest.root(group, bus2);
            }
        }

        List<List<LfBus>> members = new ArrayList<>();
        int[] position = new int[busCount];
        Arrays.fill(position, -1);
        for (LfBus bus : buses) {
            int root = MeasurementForest.root(group, bus.getNum());
            if (position[root] < 0) {
                position[root] = members.size();
                members.add(new ArrayList<>());
            }
            members.get(position[root]).add(bus);
        }
        List<LfObservability.Island> reported = new ArrayList<>(members.size());
        for (List<LfBus> member : members) {
            boolean islandObservable = observable[member.get(0).getNum()];
            String referenceBusId = null;
            if (islandObservable) {
                LfBus referenceBus = member.stream().filter(LfBus::isReference).findFirst().orElse(member.get(0));
                reference[referenceBus.getNum()] = true;
                referenceBusId = referenceBus.getId();
                member.forEach(bus -> observableIsland[bus.getNum()] = reported.size() + 1);
            }
            reported.add(new LfObservability.Island(reported.size() + 1,
                    islandObservable ? LfObservability.IslandStatus.OBSERVABLE : LfObservability.IslandStatus.NON_OBSERVABLE,
                    member.stream().map(LfBus::getId).toList(), referenceBusId));
        }
        return reported;
    }
}
