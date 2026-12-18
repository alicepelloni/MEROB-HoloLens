using UnityEngine;
using Microsoft.MixedReality.Toolkit.Utilities.Solvers;

public class CTSlicePanelLayoutController : MonoBehaviour
{
    [Header("Panel")]
    public RectTransform panel;
    public RectTransform background;
    public Orbital orbital;

    [Header("Slice images")]
    public RectTransform transverseImage;
    public RectTransform frontalImage;
    public RectTransform sagittalImage;

    [Header("Controls")]
    public Transform layoutControls;
    public Transform layoutButton;
    public Transform moveUpButton;
    public Transform moveDownButton;
    public Transform moveLeftButton;
    public Transform moveRightButton;

    [Header("Layout settings")]
    public float sliceSpacing = 235f;
    public float buttonSpacing = 55f;
    public float buttonSize = 45f;

    [Header("Movement settings")]
    public float movementStep = 0.05f;

    private bool isVertical = false;
    private bool initialized = false;

    private void Awake()
    {
        if (panel == null ||
            background == null ||
            orbital == null ||
            transverseImage == null ||
            frontalImage == null ||
            sagittalImage == null ||
            layoutControls == null ||
            layoutButton == null ||
            moveUpButton == null ||
            moveDownButton == null ||
            moveLeftButton == null ||
            moveRightButton == null)
        {
            Debug.LogError("[CT Layout] Missing references.", this);
            return;
        }

        layoutControls.localScale = Vector3.one;

        ConfigureButtons();

        initialized = true;
        ApplyLayout();
    }

    private void ConfigureButtons()
    {
        SetButton(layoutButton, 0f, 0f);
        SetButton(moveUpButton, 0f, buttonSpacing);
        SetButton(moveDownButton, 0f, -buttonSpacing);
        SetButton(moveLeftButton, -buttonSpacing, 0f);
        SetButton(moveRightButton, buttonSpacing, 0f);
    }

    private void SetButton(Transform button, float x, float y)
    {
        button.localPosition = new Vector3(x, y, -10f);

        BoxCollider box = button.GetComponent<BoxCollider>();

        if (box != null)
        {
            button.localScale = new Vector3(
                buttonSize / Mathf.Max(box.size.x, 0.0001f),
                buttonSize / Mathf.Max(box.size.y, 0.0001f),
                buttonSize / Mathf.Max(box.size.x, 0.0001f)
            );
        }
    }

    public void ToggleLayout()
    {
        if (!initialized)
            return;

        isVertical = !isVertical;
        ApplyLayout();
    }

    private void ApplyLayout()
    {
        if (isVertical)
        {
            SetPanelSize(320f, 920f);

            transverseImage.anchoredPosition =
                new Vector2(0f, 335f);

            frontalImage.anchoredPosition =
                new Vector2(0f, 335f - sliceSpacing);

            sagittalImage.anchoredPosition =
                new Vector2(0f, 335f - 2f * sliceSpacing);

            layoutControls.localPosition =
                new Vector3(0f, -345f, 0f);
        }
        else
        {
            SetPanelSize(950f, 320f);

            transverseImage.anchoredPosition =
                new Vector2(-345f, 0f);

            frontalImage.anchoredPosition =
                new Vector2(-345f + sliceSpacing, 0f);

            sagittalImage.anchoredPosition =
                new Vector2(-345f + 2f * sliceSpacing, 0f);

            layoutControls.localPosition =
                new Vector3(350f, 0f, 0f);
        }
    }

    private void SetPanelSize(float width, float height)
    {
        panel.SetSizeWithCurrentAnchors(
            RectTransform.Axis.Horizontal, width);

        panel.SetSizeWithCurrentAnchors(
            RectTransform.Axis.Vertical, height);

        background.SetSizeWithCurrentAnchors(
            RectTransform.Axis.Horizontal, width);

        background.SetSizeWithCurrentAnchors(
            RectTransform.Axis.Vertical, height);
    }

    public void MoveUp()
    {
        MovePanel(0f, movementStep);
    }

    public void MoveDown()
    {
        MovePanel(0f, -movementStep);
    }

    public void MoveLeft()
    {
        MovePanel(-movementStep, 0f);
    }

    public void MoveRight()
    {
        MovePanel(movementStep, 0f);
    }

    private void MovePanel(float x, float y)
    {
        if (!initialized)
            return;

        orbital.LocalOffset += new Vector3(x, y, 0f);
    }
}