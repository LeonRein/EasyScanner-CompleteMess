package com.rawmechatronics.easyscanner

/**
 * The tool the scanner screen works with: the calibration, the laser plane
 * or the scan. A guided step runs its own ([MainActivity] maps the step to
 * it); in the debug build's expert mode the tabs pick it.
 */
enum class Tool { VIEW, CAMERA, LASER, SCAN }
