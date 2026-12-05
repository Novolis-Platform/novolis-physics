namespace Novolis.Physics.TestSupport;

internal static class TestOutputAsciiGridRenderer
{
    public static void RenderCharRows(
        string prefix,
        string? caption,
        int rowCount,
        int colCount,
        Action<Span<char>, int> fillRow,
        Action<string> writeLine)
    {
        if (caption is not null)
            writeLine($"{prefix} {caption}");
        if (colCount == 0)
            return;

        Span<char> line = colCount <= 512 ? stackalloc char[colCount] : new char[colCount];
        for (var r = 0; r < rowCount; r++)
        {
            fillRow(line, r);
            writeLine($"{prefix} {new string(line)}");
        }
    }

    public static void RenderPaletteRows(
        string prefix,
        string? caption,
        int[,] paletteIndices,
        ReadOnlySpan<char> palette,
        char fallback,
        Action<string> writeLine)
    {
        var rowCount = paletteIndices.GetLength(0);
        var colCount = paletteIndices.GetLength(1);
        if (caption is not null)
            writeLine($"{prefix} {caption}");
        if (colCount == 0)
            return;

        Span<char> line = colCount <= 512 ? stackalloc char[colCount] : new char[colCount];
        for (var r = 0; r < rowCount; r++)
        {
            FillPaletteRow(line, paletteIndices, r, palette, fallback);
            writeLine($"{prefix} {new string(line)}");
        }
    }

    private static void FillPaletteRow(Span<char> line, int[,] paletteIndices, int row, ReadOnlySpan<char> palette, char fallback)
    {
        var colCount = paletteIndices.GetLength(1);
        for (var c = 0; c < colCount; c++)
        {
            var i = paletteIndices[row, c];
            line[c] = (uint)i < (uint)palette.Length ? palette[i] : fallback;
        }
    }
}