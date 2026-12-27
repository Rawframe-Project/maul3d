// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// The contacts and joints of the pushed bodies, found by body and solved again. The
// bodies are asked in the order they were pushed, and the rows of each have a fixed
// order, so what answers first does not hang on the workers.

#include "softbody_answer.h"

#include <string.h>

enum
{
    // How far from a pushed body the rows answer, in contacts and joints. A jelly of
    // 5.4 kg at 5 m/s presses four crates of 0.2 kg on each other 11 cm into one
    // another, a rigid block 23; with three it is 14, and more change nothing. In a
    // higher pile the fifth body down has what the fourth pushes it by as a velocity,
    // and its own rows answer that in the next substep, as they do in every step.
    ANSWER_REACH = 4,
    // How often the rows are solved, out to the furthest and back by turns. Four keep
    // a crate of 0.2 kg that 5 kg press on level; with two it rocks on its corners.
    ANSWER_SWEEPS = 4
};

int64_t m3AnswerScratchBytes(int64_t bodies, int64_t pairs, int64_t joints)
{
    const int64_t word = (int64_t)sizeof(int32_t);
    int64_t rows = pairs + joints;
    return 2 * m3StackBytes(bodies, word) + m3StackBytes(bodies, 1) + m3StackBytes(2 * rows, word) +
           3 * m3StackBytes(rows, word) + 2 * m3StackBytes(rows, 1) +
           m3StackBytes(pairs, (int64_t)sizeof(m3ContactPush));
}

bool m3TakeAnswer(m3World* world, m3SoftAnswer* answer)
{
    const int32_t word = (int32_t)sizeof(int32_t);
    int32_t bodies = world->bodies.bodyPool.maxIndex > 0 ? world->bodies.bodyPool.maxIndex : 1;
    int32_t rows = answer->contacts->count + answer->jointCount;
    rows = rows > 0 ? rows : 1;
    answer->linked = false;
    answer->heads = (int32_t*)m3StackAlloc(&world->scratch, bodies * word);
    answer->queue = (int32_t*)m3StackAlloc(&world->scratch, bodies * word);
    answer->seen = (uint8_t*)m3StackAlloc(&world->scratch, bodies);
    answer->nexts = (int32_t*)m3StackAlloc(&world->scratch, 2 * rows * word);
    answer->places = (int32_t*)m3StackAlloc(&world->scratch, rows * word);
    answer->works = (int32_t*)m3StackAlloc(&world->scratch, rows * word);
    answer->found = (uint8_t*)m3StackAlloc(&world->scratch, rows);
    answer->noted = (int32_t*)m3StackAlloc(&world->scratch, rows * word);
    answer->isNoted = (uint8_t*)m3StackAlloc(&world->scratch, rows);
    int32_t contacts = answer->contacts->count > 0 ? answer->contacts->count : 1;
    answer->before =
        (m3ContactPush*)m3StackAlloc(&world->scratch, contacts * (int32_t)sizeof(m3ContactPush));
    return answer->heads != NULL && answer->queue != NULL && answer->seen != NULL &&
           answer->nexts != NULL && answer->places != NULL && answer->works != NULL &&
           answer->found != NULL && answer->noted != NULL && answer->isNoted != NULL &&
           answer->before != NULL;
}

// The bodies of a row: a contact, or behind those a joint.
static void SidesOf(const m3SoftAnswer* answer, int32_t row, int32_t sides[2])
{
    int32_t contacts = answer->contacts->count;
    if (row < contacts)
    {
        sides[0] = answer->contacts->constraints[row].bodyA;
        sides[1] = answer->contacts->constraints[row].bodyB;
        return;
    }
    sides[0] = answer->joints[row - contacts].bodyA;
    sides[1] = answer->joints[row - contacts].bodyB;
}

static void LinkRows(const m3World* world, m3SoftAnswer* answer)
{
    const m3SolverColoring* coloring = &answer->contacts->coloring;
    int32_t contacts = answer->contacts->count;
    int32_t rows = contacts + answer->jointCount;
    for (int32_t i = 0; i < world->bodies.bodyPool.maxIndex; ++i)
    {
        answer->heads[i] = -1;
        answer->seen[i] = 0;
    }
    memset(answer->found, 0, (size_t)(rows > 0 ? rows : 1));
    memset(answer->isNoted, 0, (size_t)(rows > 0 ? rows : 1));
    answer->notedCount = 0;
    answer->pushCount = 0;
    // A group is named by the first place it has in the lists by color.
    for (int32_t color = 0; color <= M3_GRAPH_COLORS; ++color)
    {
        int32_t first = coloring->starts[color];
        for (int32_t at = first; at < coloring->starts[color + 1]; ++at)
        {
            answer->places[coloring->lists[at]] =
                color < M3_GRAPH_COLORS ? at - (at - first) % M3_LANES : at;
        }
    }
    const m3JointOrder* order = answer->order;
    for (int32_t i = 0; i < order->starts[M3_JOINT_WAVES + 1]; ++i)
    {
        int32_t unit = order->units[i];
        for (int32_t k = 0; k < (unit < 0 ? M3_LANES : 1); ++k)
        {
            int32_t joint = unit < 0 ? order->lanes[~unit].at[k] : unit;
            answer->places[contacts + joint] = contacts + i;
        }
    }
    // Each body's joints come first in its list, as in a step.
    for (int32_t row = 0; row < rows; ++row)
    {
        int32_t sides[2];
        SidesOf(answer, row, sides);
        for (int32_t k = 0; k < 2; ++k)
        {
            answer->nexts[2 * row + k] = answer->heads[sides[k]];
            answer->heads[sides[k]] = 2 * row + k;
        }
    }
    answer->linked = true;
}

void m3AskFor(const m3World* world, m3SoftAnswer* answer, int32_t body, int32_t* count)
{
    if (!answer->linked)
    {
        LinkRows(world, answer);
    }
    if (answer->seen[body] == 0)
    {
        answer->seen[body] = 1;
        answer->queue[(*count)++] = body;
    }
}

static void RunWork(m3World* world, const m3SoftAnswer* answer, int32_t work, float h, float invH)
{
    const m3ContactPlan* plan = answer->contacts;
    if (work < plan->count)
    {
        m3RunContactGroup(world, plan, work, m3_contactRelax);
        return;
    }
    m3JointPass pass = {false, h, invH};
    int32_t unit = work - plan->count;
    m3SolveJoints(world, answer->joints, answer->order, unit, unit + 1, plan->deltaPos,
                  plan->deltaRot, &pass);
}

// The rows of a body into the works, and the bodies on their other sides that move,
// which are not in the queue yet, to its end.
static void FindWorksOf(const m3World* world, m3SoftAnswer* answer, int32_t body, int32_t* found,
                        int32_t* queued)
{
    for (int32_t link = answer->heads[body]; link >= 0; link = answer->nexts[link])
    {
        int32_t work = answer->places[link / 2];
        if (answer->found[work] == 0)
        {
            answer->found[work] = 1;
            answer->works[(*found)++] = work;
        }
        int32_t sides[2];
        SidesOf(answer, link / 2, sides);
        int32_t other = sides[1 - link % 2];
        if (answer->seen[other] == 0 && world->bodies.awake[other] != 0 &&
            world->bodies.types[other] == (uint8_t)m3_dynamicBody)
        {
            answer->seen[other] = 1;
            answer->queue[(*queued)++] = other;
        }
    }
}

// Notes what a group of contacts pushes by before its first answer in this substep.
static void NoteBefore(m3SoftAnswer* answer, int32_t work)
{
    if (work < answer->contacts->count && answer->isNoted[work] == 0)
    {
        answer->isNoted[work] = 1;
        answer->noted[answer->notedCount++] = work;
        answer->pushCount +=
            m3ReadContactGroup(answer->contacts, work, &answer->before[answer->pushCount]);
    }
}

bool m3AnswerPushed(m3World* world, m3SoftAnswer* answer, int32_t count, float h, float invH)
{
    int32_t found = 0;
    int32_t queued = count;
    int32_t at = 0;
    for (int32_t step = 0; step < ANSWER_REACH; ++step)
    {
        for (int32_t end = queued; at < end; ++at)
        {
            FindWorksOf(world, answer, answer->queue[at], &found, &queued);
        }
    }
    for (int32_t i = 0; i < queued; ++i)
    {
        answer->seen[answer->queue[i]] = 0;
    }
    for (int32_t i = 0; i < found; ++i)
    {
        answer->found[answer->works[i]] = 0;
        NoteBefore(answer, answer->works[i]);
    }
    for (int32_t sweep = 0; sweep < ANSWER_SWEEPS; ++sweep)
    {
        for (int32_t i = 0; i < found; ++i)
        {
            RunWork(world, answer, answer->works[sweep % 2 == 0 ? i : found - 1 - i], h, invH);
        }
    }
    return found > 0;
}

void m3EndAnswers(m3SoftAnswer* answer)
{
    int32_t at = 0;
    for (int32_t i = 0; answer->linked && i < answer->notedCount; ++i)
    {
        at += m3SetContactGroup(answer->contacts, answer->noted[i], &answer->before[at]);
        answer->isNoted[answer->noted[i]] = 0;
    }
    answer->notedCount = 0;
    answer->pushCount = 0;
}

void m3ForgetPoses(m3SoftAnswer* answer, int32_t body)
{
    int32_t contacts = answer->contacts->count;
    for (int32_t link = answer->linked ? answer->heads[body] : -1; link >= 0;
         link = answer->nexts[link])
    {
        if (link / 2 >= contacts)
        {
            int32_t unit = answer->order->units[answer->places[link / 2] - contacts];
            if (unit < 0)
            {
                answer->order->lanes[~unit].stands = false;
            }
            else
            {
                answer->joints[unit].kept->stands = false;
            }
        }
    }
}
