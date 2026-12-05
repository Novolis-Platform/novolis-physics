using System.Globalization;
using System.Reflection;
using System.Text;

namespace Novolis.Physics.TestSupport;

internal static class TestOutputTableRenderer
{
    public static void Render<T>(
        string prefix,
        IEnumerable<T> rows,
        TableOptions opt,
        string? caption,
        IReadOnlyList<string>? columnPropertyOrder,
        Action<string> writeLine)
    {
        if (caption is not null)
            writeLine($"{prefix} {caption}");

        var rowList = CollectRows(rows, opt, out var truncated);
        if (rowList.Count == 0)
        {
            writeLine($"{prefix} (table: no rows)");
            return;
        }

        var props = ResolveProperties(typeof(T), columnPropertyOrder);
        var headers = props.Select(p => NormalizeHeader(p.Name)).ToArray();
        var formatted = FormatRows(rowList, props, opt);
        var colWidths = ComputeColumnWidths(headers, formatted, opt);
        TruncateFormattedCells(formatted, headers.Length, colWidths, opt);
        TruncateHeaderCells(headers, colWidths, opt);
        var rightNumeric = opt.RightAlignNumericColumns ? ComputeNumericColumns(formatted) : null;
        WriteFormattedTable(prefix, headers, formatted, colWidths, rightNumeric, writeLine);
        if (truncated)
            writeLine(FormattableString.Invariant($"{prefix} (table truncated: showing first {opt.MaxRows} rows)"));
    }

    private static List<T> CollectRows<T>(IEnumerable<T> rows, TableOptions opt, out bool truncated)
    {
        var rowList = new List<T>(global::System.Math.Min(opt.MaxRows, 64));
        truncated = false;
        foreach (var row in rows)
        {
            if (row is null)
                throw new ArgumentException("Row collection contains a null reference.", nameof(rows));

            if (rowList.Count >= opt.MaxRows)
            {
                truncated = true;
                break;
            }

            rowList.Add(row);
        }

        return rowList;
    }

    private static string[][] FormatRows<T>(IReadOnlyList<T> rowList, PropertyInfo[] props, TableOptions opt)
    {
        var formatted = new string[rowList.Count][];
        for (var i = 0; i < rowList.Count; i++)
        {
            formatted[i] = new string[props.Length];
            for (var j = 0; j < props.Length; j++)
            {
                var raw = FormatCellValue(props[j].GetValue(rowList[i]));
                formatted[i][j] = PrepareCellText(raw, opt);
            }
        }

        return formatted;
    }

    private static int[] ComputeColumnWidths(string[] headers, string[][] formatted, TableOptions opt)
    {
        var colWidths = new int[headers.Length];
        for (var j = 0; j < headers.Length; j++)
        {
            var w = global::System.Math.Max(opt.MinCellWidth, global::System.Math.Min(opt.MaxCellWidth, headers[j].Length));
            for (var i = 0; i < formatted.Length; i++)
                w = global::System.Math.Max(w, global::System.Math.Min(opt.MaxCellWidth, formatted[i][j].Length));
            colWidths[j] = global::System.Math.Min(opt.MaxCellWidth, global::System.Math.Max(opt.MinCellWidth, w));
        }

        return colWidths;
    }

    private static void TruncateFormattedCells(string[][] formatted, int columnCount, int[] colWidths, TableOptions opt)
    {
        for (var i = 0; i < formatted.Length; i++)
        {
            for (var j = 0; j < columnCount; j++)
                formatted[i][j] = TruncateCell(formatted[i][j], colWidths[j], opt.Ellipsis);
        }
    }

    private static void TruncateHeaderCells(string[] headers, int[] colWidths, TableOptions opt)
    {
        for (var j = 0; j < headers.Length; j++)
            headers[j] = TruncateCell(headers[j], colWidths[j], opt.Ellipsis);
    }

    private static void WriteFormattedTable(
        string prefix,
        string[] headers,
        string[][] formatted,
        int[] colWidths,
        bool[]? rightNumeric,
        Action<string> writeLine)
    {
        void Emit(string line) => writeLine($"{prefix} {line}");
        Emit(BuildHorizontalRule(colWidths));
        Emit(BuildDataRow(headers, colWidths, rightNumeric, isHeader: true));
        Emit(BuildHorizontalRule(colWidths));
        foreach (var line in formatted)
            Emit(BuildDataRow(line, colWidths, rightNumeric, isHeader: false));
        Emit(BuildHorizontalRule(colWidths));
    }

    private static bool[]? ComputeNumericColumns(string[][] formatted)
    {
        if (formatted.Length == 0)
            return null;

        var cols = formatted[0].Length;
        var flags = new bool[cols];
        for (var j = 0; j < cols; j++)
        {
            var allNumeric = true;
            for (var i = 0; i < formatted.Length; i++)
            {
                if (!double.TryParse(formatted[i][j], NumberStyles.Float, CultureInfo.InvariantCulture, out _))
                {
                    allNumeric = false;
                    break;
                }
            }

            flags[j] = allNumeric;
        }

        return flags;
    }

    private static PropertyInfo[] ResolveProperties(Type t, IReadOnlyList<string>? columnPropertyOrder)
    {
        var all = GetTableProperties(t);
        if (all.Length == 0)
            throw new InvalidOperationException($"Type {t.Name} has no public instance properties to use as columns.");
        if (columnPropertyOrder is null || columnPropertyOrder.Count == 0)
            return all;

        var map = all.ToDictionary(static p => p.Name, StringComparer.Ordinal);
        var ordered = new List<PropertyInfo>(columnPropertyOrder.Count);
        foreach (var name in columnPropertyOrder)
        {
            if (!map.TryGetValue(name, out var p))
                throw new ArgumentException($"Property '{name}' not found on {t.Name} for table column order.", nameof(columnPropertyOrder));

            ordered.Add(p);
        }

        return ordered.ToArray();
    }

    private static PropertyInfo[] GetTableProperties(Type t) =>
        t.GetProperties(BindingFlags.Public | BindingFlags.Instance | BindingFlags.DeclaredOnly)
            .Where(static p => p.CanRead && p.GetIndexParameters().Length == 0 && !IsRecordCompilerProperty(p.Name))
            .OrderBy(static p => p.MetadataToken)
            .ToArray();

    private static bool IsRecordCompilerProperty(string name) =>
        name.Equals("EqualityContract", StringComparison.Ordinal);

    private static string NormalizeHeader(string name) =>
        string.IsNullOrEmpty(name) ? "?" : name;

    private static string FormatCellValue(object? value)
    {
        if (value is null)
            return "";

        if (value is IFormattable f)
            return f.ToString(null, CultureInfo.InvariantCulture) ?? "";

        if (value is bool b)
            return b ? "true" : "false";

        return Convert.ToString(value, CultureInfo.InvariantCulture) ?? "";
    }

    private static string PrepareCellText(string raw, TableOptions opt)
    {
        if (string.IsNullOrEmpty(raw))
            return "";

        var s = raw.Replace('|', '/');
        if (!opt.FlattenWhitespaceInCells)
            return s;

        var sb = new StringBuilder(s.Length);
        var pendingSpace = false;
        for (var i = 0; i < s.Length; i++)
        {
            var ch = s[i];
            if (ch is '\r' or '\n' or '\t' or '\v' or '\f')
            {
                pendingSpace = true;
                continue;
            }

            if (ch == ' ')
            {
                pendingSpace = true;
                continue;
            }

            if (pendingSpace && sb.Length > 0)
                sb.Append(' ');

            pendingSpace = false;
            sb.Append(ch);
        }

        return sb.ToString().Trim();
    }

    private static string TruncateCell(string text, int colWidth, string ellipsis)
    {
        if (text.Length <= colWidth)
            return text;

        var ell = ellipsis.Length == 0 ? "..." : ellipsis;
        var take = colWidth - ell.Length;
        if (take <= 0)
            return ell.Length <= colWidth ? ell[..colWidth] : text[..colWidth];

        return string.Concat(text.AsSpan(0, take), ell);
    }

    private static string BuildDataRow(IReadOnlyList<string> cells, int[] colWidths, bool[]? rightNumeric, bool isHeader)
    {
        var sb = new StringBuilder(32 + cells.Count * 8);
        sb.Append('|');
        for (var i = 0; i < cells.Count; i++)
        {
            sb.Append(' ');
            var c = cells[i];
            var w = colWidths[i];
            var useRight = !isHeader && rightNumeric is not null && i < rightNumeric.Length && rightNumeric[i];
            if (c.Length < w)
            {
                if (useRight)
                    sb.Append(' ', w - c.Length).Append(c);
                else
                    sb.Append(c).Append(' ', w - c.Length);
            }
            else
            {
                sb.Append(c, 0, w);
            }

            sb.Append(" |");
        }

        return sb.ToString();
    }

    private static string BuildHorizontalRule(int[] colWidths)
    {
        var sb = new StringBuilder(8 + colWidths.Sum(w => w + 3));
        sb.Append('+');
        foreach (var w in colWidths)
        {
            sb.Append('-', w + 2);
            sb.Append('+');
        }

        return sb.ToString();
    }
}