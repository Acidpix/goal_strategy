/**
 * Lecture de la séquence de recalage (YAML) : pure logique, sans ROS.
 */

#include <cmath>
#include <fstream>
#include <sstream>

#include <gtest/gtest.h>

#include "goal_strategy/recalage_sequence.h"

using recalage::Config;
using recalage::load;
using recalage::Pose2D;
using recalage::Step;

namespace
{
const Pose2D START{ -1.159, -0.692, -M_PI / 2 };

const char* GOOD = R"(
pose: -0.9 0.75 -90
sequence: [wall Y_MAX 0.1, goto -1.0 0.2, rotate 45, wall X_MIN 0.3]
)";
} // namespace

TEST(RecalageSequence, LoadsBlue)
{
    const Config c = load(GOOD, true, START);
    ASSERT_TRUE(c.valid()) << c.error;
    EXPECT_DOUBLE_EQ(c.pose.x, -0.9);
    EXPECT_NEAR(c.pose.theta, -M_PI / 2, 1e-9);
    ASSERT_EQ(c.steps.size(), 4u);
    EXPECT_EQ(c.steps[0].wall, Wall::Y_MAX);
    EXPECT_NEAR(c.steps[2].theta, M_PI / 4, 1e-9);
    EXPECT_DOUBLE_EQ(c.steps[3].clearance, 0.3);
}

TEST(RecalageSequence, YellowIsMirrored)
{
    const Config c = load(GOOD, false, START);
    ASSERT_TRUE(c.valid()) << c.error;
    EXPECT_DOUBLE_EQ(c.pose.x, 0.9);
    EXPECT_DOUBLE_EQ(c.pose.y, 0.75);
    EXPECT_NEAR(c.pose.theta, -M_PI / 2, 1e-9);
    EXPECT_EQ(c.steps[0].wall, Wall::Y_MAX) << "les murs Y ne changent pas";
    EXPECT_DOUBLE_EQ(c.steps[1].x, 1.0);
    EXPECT_NEAR(c.steps[2].theta, 3 * M_PI / 4, 1e-9);
    EXPECT_EQ(c.steps[3].wall, Wall::X_MAX);
}

TEST(RecalageSequence, PoseDefaultsToTheLaunchPoseNeverMirrored)
{
    for (const char* yaml : { "sequence: [wall X_MIN 0.1]",
                              "{pose: launch, sequence: [wall X_MIN 0.1]}" })
    {
        for (const bool blue : { true, false })
        {
            const Config c = load(yaml, blue, START);
            ASSERT_TRUE(c.valid()) << c.error;
            EXPECT_DOUBLE_EQ(c.pose.x, START.x);
            EXPECT_DOUBLE_EQ(c.pose.theta, START.theta);
        }
    }
}

TEST(RecalageSequence, ExplicitYellowIsNotMirrored)
{
    const char* yaml = R"(
pose: -1.0 0.2 0
pose_yellow: 1.1 0.3 90
sequence: [wall X_MIN 0.1]
sequence_yellow: [wall Y_MIN 0.1, wall X_MAX 0.2]
)";
    const Config y = load(yaml, false, START);
    ASSERT_TRUE(y.valid()) << y.error;
    EXPECT_DOUBLE_EQ(y.pose.x, 1.1);
    EXPECT_NEAR(y.pose.theta, M_PI / 2, 1e-9);
    ASSERT_EQ(y.steps.size(), 2u);
    EXPECT_EQ(y.steps[1].wall, Wall::X_MAX);

    EXPECT_EQ(load(yaml, true, START).steps.size(), 1u);
}

TEST(RecalageSequence, BadStepsAreRefused)
{
    for (const char* text : { "",
                              "wall",
                              "wall X_MIN",
                              "wall NORD 0.1",
                              "wall X_MIN 0.1 0.2",
                              "wall X_MIN 0.1 avant",
                              "wall X_MIN 0.1 front 2",
                              "wall X_MIN 0,1",
                              "wall X_MIN -0.1",
                              "wall X_MIN 3",
                              "goto 0.1",
                              "goto 2 0",
                              "goto 0 0.95",
                              "goto nan 0",
                              "rotate",
                              "rotate 90deg",
                              "start",
                              "Wall X_MIN 0.1",
                              "avance 0.1" })
    {
        Step step;
        std::string error;
        EXPECT_FALSE(recalage::parseStep(text, step, error)) << text;
        EXPECT_FALSE(error.empty()) << text;
    }
}

TEST(RecalageSequence, FrontContactIsOptional)
{
    const Config c = load("sequence: [wall X_MIN 0.1, wall Y_MIN 0.1 front, wall Y_MAX 0.1 back]",
                          false,
                          START);
    ASSERT_TRUE(c.valid()) << c.error;
    EXPECT_FALSE(c.steps[0].front);
    EXPECT_TRUE(c.steps[1].front);
    EXPECT_FALSE(c.steps[2].front);
    EXPECT_EQ(c.steps[0].wall, Wall::X_MAX) << "symétrie jaune inchangée";
}

TEST(RecalageSequence, SettingsHaveDefaultsAndCanBeOverridden)
{
    const recalage::Settings defaults;
    const Config c = load("sequence: [wall X_MIN 0.1]", true, START);
    ASSERT_TRUE(c.valid()) << c.error;
    EXPECT_DOUBLE_EQ(c.settings.contact_offset_back, defaults.contact_offset_back);
    EXPECT_DOUBLE_EQ(c.settings.push_timeout, defaults.push_timeout);

    const Config o = load(
      "{settings: {contact_offset_front: 0.11, push_timeout: 7, max_correction_angle: 10},"
      " sequence: [wall X_MIN 0.1]}",
      true,
      START);
    ASSERT_TRUE(o.valid()) << o.error;
    EXPECT_DOUBLE_EQ(o.settings.contact_offset_front, 0.11);
    EXPECT_DOUBLE_EQ(o.settings.push_timeout, 7.);
    EXPECT_NEAR(o.settings.max_correction_angle, M_PI / 18, 1e-9) << "degrés dans le fichier";
    EXPECT_DOUBLE_EQ(o.settings.still_time, defaults.still_time) << "les autres restent par défaut";
}

// Un fichier faux désactive le recalage, avec la raison, sans jamais lever d'exception
TEST(RecalageSequence, BadFileDisablesTheRecalage)
{
    for (const char* yaml : { "",
                              "sequence: [",
                              "bonjour",
                              "- a\n- b",
                              "{sequence: [wall NORD 0.1]}",          // mur inconnu
                              "{sequence: [goto 0 0]}",               // aucun mur
                              "{sequence: []}",                       // vide
                              "{sequence: wall X_MIN 0.1}",           // pas une liste
                              "{pose: launch}",                       // pas de séquence
                              "{pose: 2 0 0, sequence: [wall X_MIN 0.1]}",    // hors table
                              "{pose: [1, 2], sequence: [wall X_MIN 0.1]}",   // mauvais type
                              "{sequences: [wall X_MIN 0.1]}",        // faute de frappe
                              "{zones: {}, sequence: [wall X_MIN 0.1]}",      // champ inconnu
                              "{sequence: [wall X_MIN 0.1], sequence_yellow: [x]}", // jaune faux
                              "{settings: {timeout: 5}, sequence: [wall X_MIN 0.1]}", // inconnu
                              "{settings: {push_timeout: -1}, sequence: [wall X_MIN 0.1]}",
                              "{settings: {push_timeout: 0}, sequence: [wall X_MIN 0.1]}",
                              "{settings: {contact_offset_back: 104}, sequence: [wall X_MIN 0.1]}", // mm
                              "{settings: {still_time: abc}, sequence: [wall X_MIN 0.1]}",
                              "{settings: {still_time: [1]}, sequence: [wall X_MIN 0.1]}",
                              "{settings: 3, sequence: [wall X_MIN 0.1]}" })
    {
        for (const bool blue : { true, false })
        {
            Config c;
            EXPECT_NO_THROW(c = load(yaml, blue, START)) << yaml;
            EXPECT_FALSE(c.valid()) << yaml;
            EXPECT_FALSE(c.error.empty()) << yaml;
            EXPECT_TRUE(c.steps.empty()) << yaml;
        }
    }
}

// Le fichier livré doit être valide, dans les deux couleurs
TEST(RecalageSequence, ShippedFileIsValid)
{
    std::ifstream file(RECALAGE_YAML);
    ASSERT_TRUE(file.good()) << RECALAGE_YAML;
    std::stringstream content;
    content << file.rdbuf();
    for (const bool blue : { true, false })
    {
        const Config c = load(content.str(), blue, START);
        EXPECT_TRUE(c.valid()) << c.error;
        EXPECT_EQ(c.steps.size(), 2u);
    }
}
