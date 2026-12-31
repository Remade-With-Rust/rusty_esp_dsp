# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [0.1.4](https://github.com/Remade-With-Rust/rusty_esp_dsp/compare/rusty_esp_dsp-esp-v0.1.3...rusty_esp_dsp-esp-v0.1.4) - 2026-12-31

### Fixed

- *(pie-s3)* a gain of 2.0 or more wrapped instead of clamping
- *(pie-s3)* mono_to_stereo of 16 to 23 samples ran off its buffers
- *(pie-s3)* peak_abs off a 16-byte boundary read past its input
- *(pie-s3)* sum_sq of 24 to 39 unaligned samples was zero
- refuse a stride or image size whose extent wraps

## [0.1.2](https://github.com/Remade-With-Rust/rusty_esp_dsp/compare/rusty_esp_dsp-esp-v0.1.1...rusty_esp_dsp-esp-v0.1.2) - 2026-10-18

### Other

- pie_s3.rs, as committed, under rustfmt 1.10
