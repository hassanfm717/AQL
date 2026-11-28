package com.droneai.camera

import android.content.Context
import android.graphics.ImageFormat
import android.hardware.camera2.*
import android.media.ImageReader
import android.media.MediaRecorder
import android.os.Build
import android.os.Handler
import android.os.HandlerThread
import android.util.Log
import android.view.Surface
import java.io.File

object CameraHelper {
    private var cameraDevice: CameraDevice? = null
    private var captureSession: CameraCaptureSession? = null
    private var mediaRecorder: MediaRecorder? = null
    private var backgroundThread: HandlerThread? = null
    private var backgroundHandler: Handler? = null
    private val cameraId = "0"

    fun init(context: Context) {
        startBackgroundThread()
        openCamera(context)
    }

    private fun startBackgroundThread() {
        backgroundThread = HandlerThread("Camera").also { it.start() }
        backgroundHandler = Handler(backgroundThread!!.looper)
    }

    private fun openCamera(context: Context) {
        val manager = context.getSystemService(Context.CAMERA_SERVICE) as CameraManager
        try {
            manager.openCamera(cameraId, object : CameraDevice.StateCallback() {
                override fun onOpened(camera: CameraDevice) { cameraDevice = camera }
                override fun onDisconnected(camera: CameraDevice) {
                    camera.close(); cameraDevice = null
                }
                override fun onError(camera: CameraDevice, error: Int) {
                    camera.close(); cameraDevice = null
                }
            }, backgroundHandler)
        } catch (e: Exception) {
            Log.e("AQL", "Camera open: ${e.message}")
        }
    }

    fun capturePhoto(file: File) {
        val camera = cameraDevice ?: return
        val handler = backgroundHandler ?: return
        try {
            val reader = ImageReader.newInstance(1920, 1080, ImageFormat.JPEG, 1)
            reader.setOnImageAvailableListener({ r ->
                val image = r.acquireLatestImage() ?: return@setOnImageAvailableListener
                val buffer = image.planes[0].buffer
                val bytes = ByteArray(buffer.remaining())
                buffer.get(bytes)
                file.writeBytes(bytes)
                image.close()
            }, handler)
            val surface = reader.surface
            val req = camera.createCaptureRequest(CameraDevice.TEMPLATE_STILL_CAPTURE).apply {
                addTarget(surface)
                set(CaptureRequest.CONTROL_MODE, CameraMetadata.CONTROL_MODE_AUTO)
            }
            camera.createCaptureSession(listOf(surface),
                object : CameraCaptureSession.StateCallback() {
                    override fun onConfigured(session: CameraCaptureSession) {
                        session.capture(req.build(), null, handler)
                    }
                    override fun onConfigureFailed(session: CameraCaptureSession) {}
                }, handler)
        } catch (e: Exception) {
            Log.e("AQL", "Photo: ${e.message}")
        }
    }

    fun startVideoRecording(context: Context, file: File) {
        val camera = cameraDevice ?: return
        val handler = backgroundHandler ?: return
        try {
            mediaRecorder = if (Build.VERSION.SDK_INT >= 31)
                MediaRecorder(context) else MediaRecorder()
            mediaRecorder!!.apply {
                setAudioSource(MediaRecorder.AudioSource.MIC)
                setVideoSource(MediaRecorder.VideoSource.SURFACE)
                setOutputFormat(MediaRecorder.OutputFormat.MPEG_4)
                setVideoEncoder(MediaRecorder.VideoEncoder.H264)
                setAudioEncoder(MediaRecorder.AudioEncoder.AAC)
                setVideoSize(1280, 720)
                setVideoFrameRate(30)
                setVideoEncodingBitRate(2_000_000)
                setOutputFile(file.absolutePath)
                prepare()
            }
            val surface = mediaRecorder!!.surface
            val req = camera.createCaptureRequest(CameraDevice.TEMPLATE_RECORD).apply {
                addTarget(surface)
            }
            camera.createCaptureSession(listOf(surface),
                object : CameraCaptureSession.StateCallback() {
                    override fun onConfigured(session: CameraCaptureSession) {
                        captureSession = session
                        session.setRepeatingRequest(req.build(), null, handler)
                        mediaRecorder?.start()
                    }
                    override fun onConfigureFailed(session: CameraCaptureSession) {}
                }, handler)
        } catch (e: Exception) {
            Log.e("AQL", "Video: ${e.message}")
        }
    }

    fun stopVideoRecording() {
        try { mediaRecorder?.stop() } catch (_: Exception) {}
        try { mediaRecorder?.reset() } catch (_: Exception) {}
        try { mediaRecorder?.release() } catch (_: Exception) {}
        mediaRecorder = null
        try { captureSession?.close() } catch (_: Exception) {}
        captureSession = null
    }

    fun release() {
        stopVideoRecording()
        try { cameraDevice?.close() } catch (_: Exception) {}
        cameraDevice = null
        backgroundThread?.quitSafely()
        backgroundThread = null
        backgroundHandler = null
    }
}