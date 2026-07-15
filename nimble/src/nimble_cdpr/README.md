# nimble_cdpr

## Overview
The `nimble_cdpr` package provides control and management functionalities for the Cable-Driven Parallel Robot (CDPR). It includes nodes for managing EPOS2 motor controllers and a CDPR controller.

## Getting started
1 Install Eigen library

```bash
# Install library
sudo apt-get update
sudo apt-get install libeigen3-dev
# Check the library installation
dpkg -l | grep eigen
# If library is installed the terminal shows something like:
# ii  libeigen3-dev                                     3.4.0-2ubuntu2                          all          lightweight C++ template library for linear algebra
```