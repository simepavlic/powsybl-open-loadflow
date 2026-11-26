/**
 * Copyright (c) 2026, Elia Group (https://www.eliagroup.eu)
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at http://mozilla.org/MPL/2.0/.
 * SPDX-License-Identifier: MPL-2.0
 */
package com.powsybl.openloadflow.se;

import gnu.trove.list.array.TIntArrayList;

import java.util.Arrays;

/**
 * A largest forest of network branches in which every branch is vouched for by a measured quantity
 * of its own. A flow vouches for the branch it is read on and an injection for one of the branches
 * at its bus, whichever serves best. The buses such a forest joins are the ones whose angle
 * differences, or whose voltage magnitudes, the measured quantities determine.
 *
 * <p>Each candidate is a branch paired with a quantity. The forest is a largest set of candidates
 * that is a forest of the network and uses no quantity twice, which is the intersection of a
 * graphic and a partition matroid, grown along shortest augmenting paths of the exchange graph.</p>
 *
 * @author Šime Pavlić {@literal <sime.pavlic at kickstage.com>}
 */
final class MeasurementForest {

    private static final int UNVISITED = -2;

    private static final int SOURCE = -1;

    private final int nodeCount;

    private final int[] node1;

    private final int[] node2;

    /** The quantity each candidate would use. */
    private final int[] quantity;

    private final boolean[] inForest;

    /** The candidate holding each quantity, -1 where it is free. */
    private final int[] heldBy;

    /** Quantities set aside while asking whether the forest can do without them. */
    private final boolean[] withheld;

    /** The candidates of the forest at each node. */
    private final TIntArrayList[] forestAt;

    private final int[] sideStamp;

    private int stamp;

    /**
     * @param nodeCount     the number of nodes
     * @param node1         one end of each candidate
     * @param node2         its other end
     * @param quantity      the measured quantity each candidate would use, from 0
     * @param quantityCount the number of quantities
     */
    MeasurementForest(int nodeCount, int[] node1, int[] node2, int[] quantity, int quantityCount) {
        this.nodeCount = nodeCount;
        this.node1 = node1;
        this.node2 = node2;
        this.quantity = quantity;
        inForest = new boolean[node1.length];
        heldBy = new int[quantityCount];
        Arrays.fill(heldBy, -1);
        withheld = new boolean[quantityCount];
        forestAt = new TIntArrayList[nodeCount];
        for (int node = 0; node < nodeCount; node++) {
            forestAt[node] = new TIntArrayList(2);
        }
        sideStamp = new int[nodeCount];
        growGreedily();
        while (augment()) {
            // each pass adds one branch
        }
    }

    /** Takes every candidate that fits as it comes, which leaves the augmenting paths little to do. */
    private void growGreedily() {
        int[] tree = new int[nodeCount];
        Arrays.setAll(tree, node -> node);
        for (int candidate = 0; candidate < node1.length; candidate++) {
            int root1 = root(tree, node1[candidate]);
            int root2 = root(tree, node2[candidate]);
            if (heldBy[quantity[candidate]] < 0 && root1 != root2) {
                tree[root1] = root2;
                add(candidate);
            }
        }
    }

    /** The node standing for the tree of this one in a disjoint-set forest, which it flattens on the way. */
    static int root(int[] tree, int node) {
        int root = node;
        while (tree[root] != root) {
            root = tree[root];
        }
        int current = node;
        while (tree[current] != root) {
            int next = tree[current];
            tree[current] = root;
            current = next;
        }
        return root;
    }

    private void add(int candidate) {
        inForest[candidate] = true;
        heldBy[quantity[candidate]] = candidate;
        forestAt[node1[candidate]].add(candidate);
        forestAt[node2[candidate]].add(candidate);
    }

    private void remove(int candidate) {
        inForest[candidate] = false;
        heldBy[quantity[candidate]] = -1;
        forestAt[node1[candidate]].remove(candidate);
        forestAt[node2[candidate]].remove(candidate);
    }

    /** The tree each node belongs to, numbered from 0. */
    int[] trees() {
        int[] tree = new int[nodeCount];
        Arrays.fill(tree, -1);
        int[] stack = new int[nodeCount];
        int count = 0;
        for (int start = 0; start < nodeCount; start++) {
            if (tree[start] >= 0) {
                continue;
            }
            int top = 0;
            stack[top++] = start;
            tree[start] = count;
            while (top > 0) {
                int node = stack[--top];
                TIntArrayList at = forestAt[node];
                for (int i = 0; i < at.size(); i++) {
                    int candidate = at.getQuick(i);
                    int other = node1[candidate] == node ? node2[candidate] : node1[candidate];
                    if (tree[other] < 0) {
                        tree[other] = count;
                        stack[top++] = other;
                    }
                }
            }
            count++;
        }
        return tree;
    }

    /**
     * Whether the forest would be smaller without this quantity. The forest may come back
     * rearranged, and as large as it was.
     */
    boolean needs(int measuredQuantity) {
        int holder = heldBy[measuredQuantity];
        if (holder < 0) {
            return false;
        }
        remove(holder);
        withheld[measuredQuantity] = true;
        boolean replaced = augment();
        withheld[measuredQuantity] = false;
        if (!replaced) {
            add(holder);
        }
        return !replaced;
    }

    /**
     * Adds one branch to the forest if it is not yet a largest one. A path alternates between a
     * candidate to bring in and the forest branch it displaces: the first fits the forest as it
     * is, the last uses a free quantity, each one in between takes the quantity of the branch it
     * displaces and each displaced branch is bridged by the candidate that follows it.
     */
    private boolean augment() {
        int[] tree = trees();
        int[] reachedFrom = new int[node1.length];
        Arrays.fill(reachedFrom, UNVISITED);
        int[] queue = new int[node1.length];
        int head = 0;
        int tail = 0;
        for (int candidate = 0; candidate < node1.length; candidate++) {
            if (isOutside(candidate) && tree[node1[candidate]] != tree[node2[candidate]]) {
                reachedFrom[candidate] = SOURCE;
                queue[tail++] = candidate;
            }
        }
        while (head < tail) {
            int candidate = queue[head++];
            int displaced = heldBy[quantity[candidate]];
            if (displaced < 0) {
                exchangeAlong(candidate, reachedFrom);
                return true;
            }
            if (reachedFrom[displaced] != UNVISITED) {
                continue;
            }
            reachedFrom[displaced] = candidate;
            markOneSideOf(displaced);
            for (int bridge = 0; bridge < node1.length; bridge++) {
                if (reachedFrom[bridge] == UNVISITED && isOutside(bridge)
                        && (sideStamp[node1[bridge]] == stamp) != (sideStamp[node2[bridge]] == stamp)) {
                    reachedFrom[bridge] = displaced;
                    queue[tail++] = bridge;
                }
            }
        }
        return false;
    }

    private boolean isOutside(int candidate) {
        return !inForest[candidate] && !withheld[quantity[candidate]];
    }

    /** Stamps the nodes left on the first end's side when this forest branch is taken out. */
    private void markOneSideOf(int forestBranch) {
        stamp++;
        int[] stack = new int[nodeCount];
        int top = 0;
        stack[top++] = node1[forestBranch];
        sideStamp[node1[forestBranch]] = stamp;
        while (top > 0) {
            int node = stack[--top];
            TIntArrayList at = forestAt[node];
            for (int i = 0; i < at.size(); i++) {
                int candidate = at.getQuick(i);
                if (candidate == forestBranch) {
                    continue;
                }
                int other = node1[candidate] == node ? node2[candidate] : node1[candidate];
                if (sideStamp[other] != stamp) {
                    sideStamp[other] = stamp;
                    stack[top++] = other;
                }
            }
        }
    }

    private void exchangeAlong(int last, int[] reachedFrom) {
        TIntArrayList entering = new TIntArrayList();
        int candidate = last;
        while (true) {
            entering.add(candidate);
            int displaced = reachedFrom[candidate];
            if (displaced == SOURCE) {
                break;
            }
            remove(displaced);
            candidate = reachedFrom[displaced];
        }
        for (int i = 0; i < entering.size(); i++) {
            add(entering.getQuick(i));
        }
    }
}
