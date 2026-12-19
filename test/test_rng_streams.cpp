#include "robot_simulator_state_estimation/rng_streams.hpp"

#include <random>

#include <gtest/gtest.h>

namespace rsse = robot_simulator_state_estimation;
namespace rng_stream_names = rsse::rng_stream_names;

using rsse::derive_stream_seed;
using rsse::RngStreams;

TEST(RngStreams, DeriveStreamSeedGoldenValues) {
    // FNV-1a 64-bit + splitmix64。compiler 非依存の固定値を pins する。
    EXPECT_EQ(derive_stream_seed(42, "sensor.gps.noise.gaussian.x"), 451902091u);
    EXPECT_EQ(derive_stream_seed(42, "sensor.gps.noise.gaussian.y"), 758902660u);
    EXPECT_EQ(derive_stream_seed(42, "simulator.process.x"), 1903166517u);
    EXPECT_EQ(derive_stream_seed(0, "sensor.gps.noise.gaussian.x"), 1320389902u);
}

TEST(RngStreamNames, ConstantsMatchAdoptedNames) {
    // ADR: 名前は改名・再利用しない。定数値を固定する（golden value テストは
    // リテラルを直接渡すため、定数の変更を検知できない）
    EXPECT_EQ(rng_stream_names::process_x, "simulator.process.x");
    EXPECT_EQ(rng_stream_names::process_y, "simulator.process.y");
    EXPECT_EQ(rng_stream_names::process_theta, "simulator.process.theta");
    EXPECT_EQ(rng_stream_names::gps_gaussian_x, "sensor.gps.noise.gaussian.x");
    EXPECT_EQ(rng_stream_names::gps_gaussian_y, "sensor.gps.noise.gaussian.y");
    EXPECT_EQ(rng_stream_names::gps_uniform_x, "sensor.gps.noise.uniform.x");
    EXPECT_EQ(rng_stream_names::gps_uniform_y, "sensor.gps.noise.uniform.y");
    EXPECT_EQ(rng_stream_names::gps_spike_x, "sensor.gps.noise.spike.x");
    EXPECT_EQ(rng_stream_names::gps_spike_y, "sensor.gps.noise.spike.y");
}

TEST(RngStreams, SameMasterAndNameGiveSameSequence) {
    RngStreams a(42), b(42);
    EXPECT_EQ(a.stream("simulator.process.x")(), b.stream("simulator.process.x")());
}

TEST(RngStreams, DifferentNamesGiveDifferentSequences) {
    RngStreams s(42);
    // 別名のストリームは同一の最初の値を生成しない（導出シードの衝突でないこと）
    EXPECT_NE(s.stream("simulator.process.x")(), s.stream("sensor.gps.noise.gaussian.x")());
}

TEST(RngStreams, StreamReferenceStableAcrossInsertions) {
    RngStreams s(42);
    std::mt19937* first = &s.stream("simulator.process.x");
    s.stream("sensor.gps.noise.gaussian.x");  //マップ要素を追加
    EXPECT_EQ(&s.stream("simulator.process.x"), first);
}

TEST(RngStreams, DifferentMastersGiveDifferentSequences) {
    RngStreams a(42), b(43);
    EXPECT_NE(a.stream("simulator.process.x")(), b.stream("simulator.process.x")());
}