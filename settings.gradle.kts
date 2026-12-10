pluginManagement {
    repositories {
        google {
            content {
                includeGroupByRegex("com\\.android.*")
                includeGroupByRegex("androidx.*")
                includeGroupByRegex("com\\.google.*")
            }
        }
        mavenCentral()
        gradlePluginPortal()
    }
    plugins {
        id("org.jetbrains.kotlin.jvm") version "2.0.21"
        id("org.jetbrains.kotlin.android") version "2.0.21"
        id("org.jetbrains.kotlin.plugin.compose") version "2.0.21"
        id("com.android.application") version "8.7.3"
        id("io.github.takahirom.roborazzi") version "1.39.0"
    }
}

dependencyResolutionManagement {
    repositories {
        google {
            content {
                includeGroupByRegex("com\\.android.*")
                includeGroupByRegex("androidx.*")
                includeGroupByRegex("com\\.google.*")
            }
        }
        mavenCentral()
    }
}

rootProject.name = "gnss-imu"

// core：纯 Kotlin 算法（不依赖 Android，电脑上就能跑测试）
include(":core")
// app：安卓界面。没有 Android SDK 的机器只编 core：gradle -PcoreOnly :core:test
if (!providers.gradleProperty("coreOnly").isPresent) {
    include(":app")
}
