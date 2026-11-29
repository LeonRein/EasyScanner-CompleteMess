package com.rawmechatronics.easyscanner

import android.content.Context
import android.view.LayoutInflater
import android.view.ViewGroup
import com.google.android.material.button.MaterialButtonToggleGroup

/** The debug build's expert mode: the four tool tabs and their panels. */
class ExpertTabs(private val ctx: Context, private val actions: ExpertActions) : ExpertMode {

    private val panels = ExpertPanels(ctx, actions)
    private var tabs: MaterialButtonToggleGroup? = null

    override var sensorOrientation by panels::sensorOrientation

    override fun attach(container: ViewGroup) {
        val group = LayoutInflater.from(ctx).inflate(R.layout.expert_tabs, container, false) as MaterialButtonToggleGroup
        container.removeAllViews()
        container.addView(group)
        group.check(idOf(Tool.VIEW))
        group.addOnButtonCheckedListener { _, id, checked ->
            if (checked) actions.selectTool(Tool.entries.first { idOf(it) == id })
        }
        tabs = group
    }

    override fun select(tool: Tool) {
        tabs?.takeIf { it.checkedButtonId != idOf(tool) }?.check(idOf(tool))
    }

    override fun content(s: ExpertScreen) = panels.content(s)

    companion object {
        fun idOf(tool: Tool) = when (tool) {
            Tool.VIEW -> R.id.modeView
            Tool.CAMERA -> R.id.modeCamera
            Tool.LASER -> R.id.modeLaser
            Tool.SCAN -> R.id.modeScan
        }
    }
}
